#ifndef _QNX_SOURCE
#define _QNX_SOURCE
#endif
#include "../common/ipc_proto.h"
#include "../../core/kinematics.h"
#include "../../core/simplex_fsm.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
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

/*
 * Lock-free Seqlock Mailbox:
 * Written by Receiver Thread (prio 20, CPUs 1-3), read by RT Control Thread
 * (prio 60, CPU 0). Zero mutexes on the 1 kHz real-time path!
 */
typedef struct {
    atomic_uint_fast64_t seq;
    torque_cmd_t         cmd;
    uint64_t             received_cycles;
    uint32_t             valid;
} ai_mailbox_t;

typedef struct {
    atomic_uint_fast64_t seq;
    plant_state_t        state;
} plant_snapshot_t;

static volatile sig_atomic_t g_running = 1;
static int                   g_fd_plant = -1;
static uint64_t              g_cps      = 1;
static telem_shm_t          *g_telem    = NULL;

static ai_mailbox_t          g_ai_mailbox;
static plant_snapshot_t      g_plant_snap;
static atomic_uint_fast32_t  g_sec_denials = 0;
static atomic_uint_fast32_t  g_reset_req   = 0;

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

static void mailbox_write(const torque_cmd_t *cmd, uint64_t rx_cycles) {
    uint64_t s = atomic_load_explicit(&g_ai_mailbox.seq, memory_order_relaxed);
    atomic_store_explicit(&g_ai_mailbox.seq, s + 1u, memory_order_release);
    atomic_thread_fence(memory_order_acq_rel);
    g_ai_mailbox.cmd             = *cmd;
    g_ai_mailbox.received_cycles = rx_cycles;
    g_ai_mailbox.valid           = 1u;
    atomic_store_explicit(&g_ai_mailbox.seq, s + 2u, memory_order_release);
}

static bool mailbox_try_read(torque_cmd_t *out_cmd, uint64_t *out_rx_cycles) {
    for (int tries = 0; tries < 4; ++tries) {
        uint64_t s1 = atomic_load_explicit(&g_ai_mailbox.seq, memory_order_acquire);
        if (s1 & 1u) continue;
        torque_cmd_t tmp = g_ai_mailbox.cmd;
        uint64_t rx      = g_ai_mailbox.received_cycles;
        uint32_t valid   = g_ai_mailbox.valid;
        uint64_t s2 = atomic_load_explicit(&g_ai_mailbox.seq, memory_order_acquire);
        if (s1 == s2) {
            if (!valid) return false;
            *out_cmd       = tmp;
            *out_rx_cycles = rx;
            return true;
        }
    }
    return false;
}

static void plant_snap_write(const plant_state_t *ps) {
    uint64_t s = atomic_load_explicit(&g_plant_snap.seq, memory_order_relaxed);
    atomic_store_explicit(&g_plant_snap.seq, s + 1u, memory_order_release);
    atomic_thread_fence(memory_order_acq_rel);
    g_plant_snap.state = *ps;
    atomic_store_explicit(&g_plant_snap.seq, s + 2u, memory_order_release);
}

static void plant_snap_read(plant_state_t *out) {
    for (int tries = 0; tries < 32; ++tries) {
        uint64_t s1 = atomic_load_explicit(&g_plant_snap.seq, memory_order_acquire);
        if (s1 & 1u) continue;
        plant_state_t tmp = g_plant_snap.state;
        uint64_t s2 = atomic_load_explicit(&g_plant_snap.seq, memory_order_acquire);
        if (s1 == s2) {
            *out = tmp;
            return;
        }
    }
    memset(out, 0, sizeof(*out));
}

/* Resource Manager devctl handler (runs on Receiver Thread: prio 20, CPUs 1-3) */
static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }

    int nbytes = 0;
    void *data = _DEVCTL_DATA(msg->i);

    switch (msg->i.dcmd) {
    case DCMD_GATE_PROPOSE_AI: {
        if ((size_t)msg->i.nbytes < sizeof(torque_cmd_t)) return EINVAL;
        const torque_cmd_t *cmd = (const torque_cmd_t *)data;
        mailbox_write(cmd, ClockCycles());
        nbytes = 0;
        break;
    }

    case DCMD_GATE_GET_STATE: {
        if ((size_t)msg->i.nbytes < sizeof(plant_state_t)) return EINVAL;
        plant_state_t *out = (plant_state_t *)data;
        plant_snap_read(out);
        nbytes = (int)sizeof(plant_state_t);
        break;
    }

    case DCMD_GATE_CTL: {
        if ((size_t)msg->i.nbytes < sizeof(ctl_cmd_t)) return EINVAL;
        struct _client_info cinfo;
        if (ConnectClientInfo(ctp->info.scoid, &cinfo, 0) != 0) {
            return EPERM;
        }
        const ctl_cmd_t *ctl = (const ctl_cmd_t *)data;
        if (cinfo.cred.euid == SIMPLEX_UID_AI &&
            ctl->cmd_type != CTL_CMD_REPORT_SEC_DENIAL) {
            return EPERM;
        }
        if (ctl->cmd_type == CTL_CMD_SET_TARGET || ctl->cmd_type == CTL_CMD_SET_HUMAN) {
            ctl_cmd_t fwd = *ctl;
            devctl(g_fd_plant, DCMD_PLANT_SET_SCENE, &fwd, sizeof(fwd), NULL);
        } else if (ctl->cmd_type == CTL_CMD_RESET_STATS) {
            atomic_store_explicit(&g_reset_req, 1u, memory_order_release);
        } else if (ctl->cmd_type == CTL_CMD_REPORT_SEC_DENIAL) {
            uint32_t inc = (ctl->arg0 >= 1.0) ? (uint32_t)ctl->arg0 : 1u;
            atomic_fetch_add_explicit(&g_sec_denials, inc, memory_order_relaxed);
        }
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

static dispatch_t *g_dpp      = NULL;
static int         g_resmgr_id = -1;

/* Thread 2: Resource Manager server for /dev/safety_gate (prio 20, CPU 3) */
static void *resmgr_server_thread(void *arg) {
    (void)arg;
    unsigned runmask = 0x08u; /* CPU 3 (single-CPU mask required by QNX 8.0) */
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask) != 0) {
        perror("simplex-gate: ThreadCtl resmgr RUNMASK");
        return NULL;
    }

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 20;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    dispatch_context_t *ctp = dispatch_context_alloc(g_dpp);
    while (g_running) {
        ctp = dispatch_block(ctp);
        if (!ctp) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }

    dispatch_context_free(ctp);
    return NULL;
}

/* Thread 1 (main): Hard Real-Time 1 kHz Control Loop (CPU 0, SCHED_FIFO prio 60) */
static void run_rt_control_loop(void) {
    unsigned runmask = 0x01u; /* Isolated CPU 0 */
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask) != 0) {
        perror("simplex-gate: ThreadCtl RT RUNMASK");
        return;
    }

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 60;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        perror("simplex-gate: sched_setscheduler prio 60");
    }

    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, 60, PULSE_CODE_TICK_1KHZ, 0);

    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) != 0) {
        perror("simplex-gate: timer_create");
        return;
    }

    struct itimerspec its;
    its.it_value.tv_sec     = 0;
    its.it_value.tv_nsec    = 1000000L; /* 1 ms (1 kHz) */
    its.it_interval.tv_sec  = 0;
    its.it_interval.tv_nsec = 1000000L;
    timer_settime(tid, 0, &its, NULL);

    simplex_fsm_t fsm;
    simplex_fsm_init(&fsm);

    uint64_t tick           = 0;
    uint64_t t_prev         = 0;
    uint32_t missed_ticks   = 0;
    uint32_t ai_respawns    = 0;
    uint64_t last_ai_seq    = 0;
    bool     ai_seen_once   = false;
    uint64_t last_switch_cy = 0;

    const uint64_t period_nom_cy  = g_cps / 1000ULL;           /* 1.0 ms */
    const uint64_t period_miss_cy = (g_cps * 20ULL) / 10000ULL;/* 2.0 ms (skipped 1 kHz period) */

    torque_cmd_t last_prop;
    memset(&last_prop, 0, sizeof(last_prop));
    uint64_t last_rx_cycles = 0;

    struct _pulse pulse;

    /* ZERO malloc, ZERO printf, ZERO blocking I/O inside this 1 kHz loop */
    while (g_running) {
        if (MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL) == -1) {
            continue;
        }
        if (pulse.code != PULSE_CODE_TICK_1KHZ) {
            continue;
        }

        const uint64_t t_start = ClockCycles();
        uint64_t period_cy = (t_prev != 0) ? (t_start - t_prev) : period_nom_cy;
        t_prev = t_start;

        if (atomic_exchange_explicit(&g_reset_req, 0u, memory_order_acq_rel)) {
            missed_ticks          = 0;
            g_telem->max_jitter_us = 0;
            memset(g_telem->jitter_hist_us, 0, sizeof(g_telem->jitter_hist_us));
            if (fsm.state == STATE_ESTOP) {
                simplex_fsm_init(&fsm);
            }
        }

        if (tick > 2 && period_cy > period_miss_cy) {
            missed_ticks++;
        }

        /* 1. Read plant state from trusted /dev/robot_hw */
        plant_state_t ps;
        memset(&ps, 0, sizeof(ps));
        int rc_get = devctl(g_fd_plant, DCMD_PLANT_GET_STATE, &ps, sizeof(ps), NULL);
        plant_snap_write(&ps);

        /* 2. Non-blocking seqlock read of latest AI proposal */
        torque_cmd_t prop;
        uint64_t rx_cy = 0;
        bool has_prop = mailbox_try_read(&prop, &rx_cy);
        if (has_prop) {
            if (ai_seen_once && prop.seq < last_ai_seq) {
                /* Sequence reset indicates HAM respawned simplex-ai */
                ai_respawns++;
            }
            ai_seen_once   = true;
            last_ai_seq    = prop.seq;
            last_prop      = prop;
            last_rx_cycles = rx_cy;
        }

        const uint64_t age_cy = (ai_seen_once && t_start >= last_rx_cycles)
            ? (t_start - last_rx_cycles)
            : 0ULL;
        const double age_ms = ai_seen_once
            ? simplex_cycles_to_ms(age_cy, g_cps)
            : 1e6;

        /* 3. Execute 3-tier Simplex FSM + 2nd-order ECBF */
        simplex_input_t in;
        in.q[0]            = ps.q[0];
        in.q[1]            = ps.q[1];
        in.qd[0]           = ps.qd[0];
        in.qd[1]           = ps.qd[1];
        in.human_pos[0]    = ps.human_pos[0];
        in.human_pos[1]    = ps.human_pos[1];
        in.tau_ai[0]       = last_prop.tau[0];
        in.tau_ai[1]       = last_prop.tau[1];
        in.proposal_age_ms = age_ms;
        in.ai_connected    = ai_seen_once;
        in.plant_estop     = (rc_get != EOK) || (ps.watchdog_tripped != 0u);

        const uint64_t t_fsm0 = ClockCycles();
        simplex_output_t out;
        simplex_fsm_step(&fsm, &in, &out);
        const uint64_t t_fsm1 = ClockCycles();

        if (out.state_changed &&
            (out.state == STATE_CBF_SHIELD || out.state == STATE_FALLBACK)) {
            last_switch_cy = t_fsm1 - t_fsm0;
        }

        /* 4. Write verified torque command to /dev/robot_hw */
        torque_cmd_t act;
        act.seq              = tick;
        act.timestamp_cycles = t_fsm1;
        act.tau[0]           = out.tau_out[0];
        act.tau[1]           = out.tau_out[1];
        act.flags            = (uint32_t)out.state;
        act.reserved         = 0u;
        devctl(g_fd_plant, DCMD_PLANT_SET_TORQUE, &act, sizeof(act), NULL);

        const uint64_t t_end   = ClockCycles();
        const uint64_t exec_cy = t_end - t_start;

        /* 5. Publish telemetry to lock-free seqlock SHM */
        const int64_t diff_cy = (int64_t)period_cy - (int64_t)period_nom_cy;
        const uint64_t abs_cy = (diff_cy < 0) ? (uint64_t)(-diff_cy) : (uint64_t)diff_cy;
        const uint64_t jit_us = (uint64_t)simplex_cycles_to_us(abs_cy, g_cps);
        uint32_t bin = (uint32_t)(jit_us / 10ULL);
        if (bin >= TELEM_HIST_BINS) bin = TELEM_HIST_BINS - 1u;

        double ee[2];
        cobot_fk_ee(ps.q, ee);

        const uint64_t wseq = atomic_load_explicit(&g_telem->write_seq, memory_order_relaxed);
        atomic_store_explicit(&g_telem->write_seq, wseq + 1u, memory_order_release);

        telem_sample_t *s = &g_telem->ring[tick % TELEM_RING_SIZE];
        s->tick          = tick;
        s->cycles_period = period_cy;
        s->cycles_exec   = exec_cy;
        s->cycles_switch = last_switch_cy;
        s->q[0]          = ps.q[0];
        s->q[1]          = ps.q[1];
        s->qd[0]         = ps.qd[0];
        s->qd[1]         = ps.qd[1];
        s->ee_pos[0]     = ee[0];
        s->ee_pos[1]     = ee[1];
        s->human_pos[0]  = ps.human_pos[0];
        s->human_pos[1]  = ps.human_pos[1];
        s->target_q[0]   = ps.target_q[0];
        s->target_q[1]   = ps.target_q[1];
        s->tau_ai[0]     = last_prop.tau[0];
        s->tau_ai[1]     = last_prop.tau[1];
        s->tau_out[0]    = out.tau_out[0];
        s->tau_out[1]    = out.tau_out[1];
        s->barrier_h     = out.barrier_h;
        s->state         = (uint32_t)out.state;
        s->fault_mask    = out.fault_mask;
        s->missed_ticks  = missed_ticks;
        s->ai_respawns   = ai_respawns;
        s->sec_denials   = atomic_load_explicit(&g_sec_denials, memory_order_relaxed);
        s->reserved      = 0u;

        if (tick > 2) {
            g_telem->jitter_hist_us[bin]++;
            if (jit_us > g_telem->max_jitter_us) {
                g_telem->max_jitter_us = jit_us;
            }
        }
        g_telem->total_ticks        = tick + 1u;
        g_telem->total_missed_ticks = missed_ticks;

        atomic_store_explicit(&g_telem->write_seq, wseq + 2u, memory_order_release);
        tick++;
    }

    timer_delete(tid);
    ConnectDetach(coid);
    ChannelDestroy(chid);
}

int main(void) {
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        perror("simplex-gate: mlockall");
    }

    g_cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    /* Open /dev/robot_hw (retry briefly while simplex-plant attaches) */
    for (int i = 0; i < 40; ++i) {
        g_fd_plant = open(SIMPLEX_DEV_PLANT, O_RDWR);
        if (g_fd_plant >= 0) break;
        usleep(50000);
    }
    if (g_fd_plant < 0) {
        perror("simplex-gate: open " SIMPLEX_DEV_PLANT);
        return EXIT_FAILURE;
    }

    /* Create lock-free telemetry shared memory */
    int shm_fd = shm_open(SIMPLEX_SHM_TELEM, O_CREAT | O_RDWR, 0644);
    if (shm_fd < 0) {
        perror("simplex-gate: shm_open " SIMPLEX_SHM_TELEM);
        return EXIT_FAILURE;
    }
    if (ftruncate(shm_fd, (off_t)sizeof(telem_shm_t)) != 0) {
        perror("simplex-gate: ftruncate");
        return EXIT_FAILURE;
    }
    g_telem = (telem_shm_t *)mmap(NULL, sizeof(telem_shm_t),
                                  PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (g_telem == MAP_FAILED) {
        perror("simplex-gate: mmap telem");
        return EXIT_FAILURE;
    }
    memset(g_telem, 0, sizeof(*g_telem));
    g_telem->cycles_per_sec = g_cps;

    /* Attach /dev/safety_gate before dropping to gate UID/GID */
    int chid_srv = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (chid_srv == -1) {
        perror("simplex-gate: ChannelCreate resmgr");
        return EXIT_FAILURE;
    }
    g_dpp = dispatch_create_channel(chid_srv, 0);
    if (!g_dpp) {
        perror("simplex-gate: dispatch_create_channel");
        return EXIT_FAILURE;
    }

    static resmgr_connect_funcs_t cfuncs;
    static resmgr_io_funcs_t      ifuncs;
    static iofunc_attr_t          attr;
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max   = 1;
    rattr.msg_max_size = 2048;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs, _RESMGR_IO_NFUNCS, &ifuncs);
    ifuncs.devctl = io_devctl;
    iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);

    g_resmgr_id = resmgr_attach(g_dpp, &rattr, SIMPLEX_DEV_GATE,
                                _FTYPE_ANY, 0, &cfuncs, &ifuncs, &attr);
    if (g_resmgr_id == -1) {
        perror("simplex-gate: resmgr_attach " SIMPLEX_DEV_GATE);
        return EXIT_FAILURE;
    }

    pthread_t srv_tid;
    if (pthread_create(&srv_tid, NULL, resmgr_server_thread, NULL) != 0) {
        perror("simplex-gate: pthread_create resmgr");
        return EXIT_FAILURE;
    }

    fprintf(stdout, "[simplex-gate] Running 1 kHz RT loop on CPU 0 (SCHED_FIFO 60), serving %s\n",
            SIMPLEX_DEV_GATE);
    fflush(stdout);

    run_rt_control_loop();

    pthread_cancel(srv_tid);
    pthread_join(srv_tid, NULL);
    resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
    dispatch_destroy(g_dpp);
    munmap(g_telem, sizeof(*g_telem));
    close(g_fd_plant);
    return EXIT_SUCCESS;
}
