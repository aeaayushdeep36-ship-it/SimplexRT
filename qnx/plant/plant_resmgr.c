#ifndef _QNX_SOURCE
#define _QNX_SOURCE
#endif
#include "../common/ipc_proto.h"
#include "../../core/kinematics.h"
#include "../../core/fallback_ctrl.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/syspage.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_running = 1;
static pthread_mutex_t       g_state_mtx;
static plant_state_t         g_plant;
static uint64_t              g_last_cmd_cycles = 0;
static uint64_t              g_cps             = 1;

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }

    int nbytes = 0;
    void *data = _DEVCTL_DATA(msg->i);

    switch (msg->i.dcmd) {
    case DCMD_PLANT_GET_STATE: {
        if ((size_t)msg->i.nbytes < sizeof(plant_state_t)) return EINVAL;
        plant_state_t *out = (plant_state_t *)data;
        pthread_mutex_lock(&g_state_mtx);
        g_plant.timestamp_cycles = ClockCycles();
        *out = g_plant;
        pthread_mutex_unlock(&g_state_mtx);
        nbytes = (int)sizeof(plant_state_t);
        break;
    }

    case DCMD_PLANT_SET_TORQUE: {
        if ((size_t)msg->i.nbytes < sizeof(torque_cmd_t)) return EINVAL;
        const torque_cmd_t *cmd = (const torque_cmd_t *)data;
        pthread_mutex_lock(&g_state_mtx);
        g_last_cmd_cycles        = ClockCycles();
        g_plant.watchdog_tripped = 0u;
        g_plant.last_torque[0]   = cmd->tau[0];
        g_plant.last_torque[1]   = cmd->tau[1];
        cobot_rk4_step(g_plant.q, g_plant.qd, cmd->tau, COBOT_DT);
        g_plant.tick++;
        g_plant.timestamp_cycles = g_last_cmd_cycles;
        pthread_mutex_unlock(&g_state_mtx);
        nbytes = 0;
        break;
    }

    case DCMD_PLANT_SET_SCENE: {
        if ((size_t)msg->i.nbytes < sizeof(ctl_cmd_t)) return EINVAL;
        const ctl_cmd_t *ctl = (const ctl_cmd_t *)data;
        pthread_mutex_lock(&g_state_mtx);
        if (ctl->cmd_type == CTL_CMD_SET_TARGET) {
            g_plant.target_q[0] = cobot_clamp(ctl->arg0, COBOT_Q1_MIN, COBOT_Q1_MAX);
            g_plant.target_q[1] = cobot_clamp(ctl->arg1, COBOT_Q2_MIN, COBOT_Q2_MAX);
        } else if (ctl->cmd_type == CTL_CMD_SET_HUMAN) {
            g_plant.human_pos[0] = ctl->arg0;
            g_plant.human_pos[1] = ctl->arg1;
        }
        pthread_mutex_unlock(&g_state_mtx);
        nbytes = 0;
        break;
    }

    default:
        return ENOSYS;
    }

    memset(&msg->o, 0, sizeof(msg->o));
    msg->o.ret_val = 0;
    msg->o.nbytes  = nbytes;
    return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + (size_t)nbytes);
}

/* Independent 2 ms hardware dead-man watchdog thread (CPU 0, SCHED_FIFO prio 56) */
static void *watchdog_thread(void *arg) {
    (void)arg;
    unsigned runmask = 0x01u; /* CPU 0 (same CPU as gate, prio 56 < gate prio 60) */
    ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask);

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 56;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, 56, PULSE_CODE_WD_2MS, 0);

    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) != 0) {
        return NULL;
    }

    struct itimerspec its;
    its.it_value.tv_sec     = 0;
    its.it_value.tv_nsec    = 2000000L; /* 2 ms */
    its.it_interval.tv_sec  = 0;
    its.it_interval.tv_nsec = 2000000L;
    timer_settime(tid, 0, &its, NULL);

    struct _pulse pulse;
    const uint64_t wd_limit_cycles = (g_cps * 20ULL) / 1000ULL; /* 20 ms */

    while (g_running) {
        if (MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL) == -1) {
            continue;
        }
        if (pulse.code != PULSE_CODE_WD_2MS) {
            continue;
        }

        const uint64_t now = ClockCycles();
        pthread_mutex_lock(&g_state_mtx);
        if (g_last_cmd_cycles != 0 && (now - g_last_cmd_cycles) > wd_limit_cycles) {
            double u_brake[2];
            fallback_estop_torque(g_plant.q, g_plant.qd, u_brake);
            /* Step 2 ms of braking in two 1 ms RK4 sub-steps */
            cobot_rk4_step(g_plant.q, g_plant.qd, u_brake, COBOT_DT);
            cobot_rk4_step(g_plant.q, g_plant.qd, u_brake, COBOT_DT);
            g_plant.last_torque[0]   = u_brake[0];
            g_plant.last_torque[1]   = u_brake[1];
            g_plant.watchdog_tripped = 1u;
            g_plant.timestamp_cycles = now;
        }
        pthread_mutex_unlock(&g_state_mtx);
    }

    timer_delete(tid);
    ConnectDetach(coid);
    ChannelDestroy(chid);
    return NULL;
}

int main(void) {
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    /* Lock all memory pages in RAM to prevent page faults */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        perror("simplex-plant: mlockall");
    }

    /* Pin to CPU 0 (prio 55 < gate prio 60; avoids cross-CPU IPI on devctl) */
    unsigned runmask = 0x01u;
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask) != 0) {
        perror("simplex-plant: ThreadCtl RUNMASK");
        return EXIT_FAILURE;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 55;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        perror("simplex-plant: sched_setscheduler");
    }

    g_cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    pthread_mutexattr_t mattr;
    pthread_mutexattr_init(&mattr);
    pthread_mutexattr_setprotocol(&mattr, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&g_state_mtx, &mattr);
    pthread_mutexattr_destroy(&mattr);

    /* Initial cobot state: resting near home, human hand outside workspace */
    memset(&g_plant, 0, sizeof(g_plant));
    g_plant.q[0]         = -0.8;
    g_plant.q[1]         = -0.4;
    g_plant.target_q[0]  =  0.5;
    g_plant.target_q[1]  =  0.6;
    g_plant.human_pos[0] =  1.5;
    g_plant.human_pos[1] =  1.5;

    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("simplex-plant: dispatch_create");
        return EXIT_FAILURE;
    }

    resmgr_attr_t resmgr_attr;
    memset(&resmgr_attr, 0, sizeof(resmgr_attr));
    resmgr_attr.nparts_max   = 1;
    resmgr_attr.msg_max_size = 2048;

    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t      io_funcs;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
                     _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.devctl = io_devctl;

    /* Strict POSIX DAC: 0660 owned by gate (1000) : plant (1001) -> denies AI (2002) */
    iofunc_attr_t attr;
    iofunc_attr_init(&attr, S_IFCHR | 0660, NULL, NULL);
    attr.uid = SIMPLEX_UID_GATE;
    attr.gid = SIMPLEX_GID_PLANT;

    int id = resmgr_attach(dpp, &resmgr_attr, SIMPLEX_DEV_PLANT,
                           _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr);
    if (id == -1) {
        perror("simplex-plant: resmgr_attach " SIMPLEX_DEV_PLANT);
        return EXIT_FAILURE;
    }

    pthread_t wd_tid;
    pthread_create(&wd_tid, NULL, watchdog_thread, NULL);

    fprintf(stdout, "[simplex-plant] Serving %s (CPU 2, SCHED_FIFO 55, mode 0660 uid=%d gid=%d)\n",
            SIMPLEX_DEV_PLANT, SIMPLEX_UID_GATE, SIMPLEX_GID_PLANT);
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (g_running) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }

    pthread_join(wd_tid, NULL);
    dispatch_context_free(ctp);
    resmgr_detach(dpp, id, _RESMGR_DETACH_ALL);
    dispatch_destroy(dpp);
    return EXIT_SUCCESS;
}
