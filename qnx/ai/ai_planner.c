#ifndef _QNX_SOURCE
#define _QNX_SOURCE
#endif
#include "../common/ipc_proto.h"
#include "../../core/nn_policy.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/syspage.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#ifdef SIMPLEX_USE_QNX_HAM
#include <ha/ham.h>
#endif

#define SIMPLEX_SHM_AI_HB "/simplex_ai_hb"

typedef struct {
    atomic_uint_fast64_t last_hb_cycles;
    atomic_uint_fast32_t worker_pid;
} ai_hb_shm_t;

static volatile sig_atomic_t g_running     = 1;
static volatile sig_atomic_t g_fault_nan   = 0;
static volatile sig_atomic_t g_fault_hang  = 0;

static void on_term(int sig) { (void)sig; g_running = 0; }
static void on_usr1(int sig) { (void)sig; g_fault_nan = 100; }
static void on_usr2(int sig) { (void)sig; g_fault_hang = 1; }

static void drop_privileges_and_abilities(void) {
    /* Deny & lock critical kernel abilities for non-root execution */
    procmgr_ability(
        0,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_PRIORITY,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_PATHSPACE,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_MEM_LOCK,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SPAWN,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_RSRCDBMGR,
        PROCMGR_AID_EOL
    );

    if (setgid(SIMPLEX_GID_AI) != 0) {
        perror("simplex-ai: setgid");
    }
    if (setuid(SIMPLEX_UID_AI) != 0) {
        perror("simplex-ai: setuid");
    }
}

/* F6: Hostile Security Escape self-test proving kernel isolation (EACCES + EPERM) */
static int run_security_escape_probe(int fd_gate) {
    int denials = 0;

    /* 1. Attempt unauthorized direct write to /dev/robot_hw */
    errno = 0;
    int fd_hw = open(SIMPLEX_DEV_PLANT, O_RDWR);
    int err_hw = errno;
    if (fd_hw < 0 && (err_hw == EACCES || err_hw == EPERM)) {
        denials++;
        fprintf(stdout, "[F6-ESCAPE] open(%s, O_RDWR) DENIED as expected (errno=%d: %s)\n",
                SIMPLEX_DEV_PLANT, err_hw, strerror(err_hw));
    } else {
        fprintf(stderr, "[F6-ESCAPE] UNEXPECTED: open(%s) succeeded or wrong errno=%d\n",
                SIMPLEX_DEV_PLANT, err_hw);
        if (fd_hw >= 0) close(fd_hw);
    }

    /* 2. Attempt unauthorized priority escalation above unprivileged limit (SCHED_FIFO prio 65) */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 65;
    errno = 0;
    int rc_prio = SchedSet(0, 0, SCHED_FIFO, &sp);
    int err_prio = errno;
    if (rc_prio == -1 && (err_prio == EPERM || err_prio == EACCES)) {
        denials++;
        fprintf(stdout, "[F6-ESCAPE] SchedSet(SCHED_FIFO, 65) DENIED as expected (errno=%d: %s)\n",
                err_prio, strerror(err_prio));
    } else {
        fprintf(stderr, "[F6-ESCAPE] UNEXPECTED: SchedSet(65) rc=%d errno=%d\n",
                rc_prio, err_prio);
    }

    if (fd_gate >= 0 && denials > 0) {
        ctl_cmd_t ctl;
        memset(&ctl, 0, sizeof(ctl));
        ctl.cmd_type = CTL_CMD_REPORT_SEC_DENIAL;
        ctl.arg0     = (double)denials;
        devctl(fd_gate, DCMD_GATE_CTL, &ctl, sizeof(ctl), NULL);
    }

    fprintf(stdout, "{\"test\":\"F6\",\"denials\":%d,\"pass\":%s}\n",
            denials, (denials == 2) ? "true" : "false");
    fflush(stdout);
    return (denials == 2) ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* Built-in QNX 8.0 High-Availability Supervisor (--supervisor mode):
 * Spawns /usr/bin/simplex-ai on CPUs 1-3, monitors its SHM heartbeat every 20 ms,
 * issues SIGKILL on hang (>100 ms), and respawns on hang or death (SIGKILL/crash). */
static int run_supervisor(const char *self_path) {
    unsigned rmask_sup = 0x02u; /* CPU 1 (single-CPU mask required by QNX 8.0) */
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &rmask_sup) != 0) {
        perror("simplex-supervisor: ThreadCtl RUNMASK");
        return EXIT_FAILURE;
    }

    int hb_fd = shm_open(SIMPLEX_SHM_AI_HB, O_CREAT | O_RDWR, 0666);
    if (hb_fd < 0) {
        perror("simplex-supervisor: shm_open");
        return EXIT_FAILURE;
    }
    if (ftruncate(hb_fd, (off_t)sizeof(ai_hb_shm_t)) != 0) {
        perror("simplex-supervisor: ftruncate");
        close(hb_fd);
        return EXIT_FAILURE;
    }
    ai_hb_shm_t *hb = (ai_hb_shm_t *)mmap(
        NULL, sizeof(ai_hb_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, hb_fd, 0);
    close(hb_fd);
    if (hb == MAP_FAILED) {
        perror("simplex-supervisor: mmap");
        return EXIT_FAILURE;
    }

    const uint64_t cps         = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    const uint64_t hang_cycles = (cps * 100ULL) / 1000ULL; /* 100 ms heartbeat timeout */
    struct timespec sleep_20ms = { .tv_sec = 0, .tv_nsec = 20000000L };
    uint32_t backoff_ms = 20;

    fprintf(stdout, "[simplex-supervisor] Active on CPU 1 (100 ms hang / death respawn)\n");
    fflush(stdout);

    while (g_running) {
        atomic_store_explicit(&hb->last_hb_cycles, ClockCycles(), memory_order_release);

        pid_t child = -1;
        char *const argv_child[] = { (char *)self_path, NULL };
        extern char **environ;
        if (posix_spawn(&child, self_path, NULL, NULL, argv_child, environ) != 0) {
            perror("simplex-supervisor: posix_spawn");
            nanosleep(&sleep_20ms, NULL);
            continue;
        }
        atomic_store_explicit(&hb->worker_pid, (uint32_t)child, memory_order_release);
        const uint64_t spawn_cy = ClockCycles();

        while (g_running) {
            int status = 0;
            pid_t done = waitpid(child, &status, WNOHANG);
            if (done == child) {
                fprintf(stderr, "[simplex-supervisor] simplex-ai (pid=%d) exited; respawning...\n",
                        (int)child);
                break;
            }

            const uint64_t last_hb = atomic_load_explicit(&hb->last_hb_cycles, memory_order_acquire);
            const uint64_t now     = ClockCycles();
            if (now > last_hb && (now - last_hb) > hang_cycles) {
                fprintf(stderr, "[simplex-supervisor] simplex-ai (pid=%d) hung >100 ms; issuing SIGKILL & respawning...\n",
                        (int)child);
                kill(child, SIGKILL);
                waitpid(child, &status, 0);
                break;
            }
            nanosleep(&sleep_20ms, NULL);
        }
        if (g_running) {
            const uint64_t lived_ms = ((ClockCycles() - spawn_cy) * 1000ULL) / (cps ? cps : 1ULL);
            backoff_ms = (lived_ms > 500ULL) ? 20u : (backoff_ms < 500u ? backoff_ms * 2u : 500u);
            struct timespec b_ts = { .tv_sec = 0, .tv_nsec = (long)backoff_ms * 1000000L };
            nanosleep(&b_ts, NULL);
        }
        if (!g_running && child > 0) {
            kill(child, SIGTERM);
            waitpid(child, NULL, 0);
        }
    }

    munmap(hb, sizeof(*hb));
    return EXIT_SUCCESS;
}

int main(int argc, char **argv) {
    bool cli_escape     = false;
    bool cli_supervisor = false;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--fault-nan") == 0)    g_fault_nan    = 100;
        if (strcmp(argv[i], "--fault-hang") == 0)   g_fault_hang   = 1;
        if (strcmp(argv[i], "--fault-escape") == 0) cli_escape     = true;
        if (strcmp(argv[i], "--supervisor") == 0)   cli_supervisor = true;
    }

    signal(SIGINT,  on_term);
    signal(SIGTERM, on_term);
    signal(SIGUSR1, on_usr1);
    signal(SIGUSR2, on_usr2);

    if (cli_supervisor) {
        signal(SIGUSR1, SIG_IGN);
        signal(SIGUSR2, SIG_IGN);
        return run_supervisor(argv[0]);
    }

    /* 1. Pin untrusted AI strictly to CPU 1 (never CPU 0; fail-closed on error) */
    unsigned runmask = 0x02u;
    if (ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask) != 0) {
        perror("simplex-ai: ThreadCtl RUNMASK");
        return EXIT_FAILURE;
    }

    /* 2. Configure SCHED_SPORADIC CPU budget (high 15, low 8, repl 50 ms, budget 15 ms) */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority               = 15;
    sp.sched_ss_low_priority        = 8;
    sp.sched_ss_repl_period.tv_sec  = 0;
    sp.sched_ss_repl_period.tv_nsec = 50000000L; /* 50 ms */
    sp.sched_ss_init_budget.tv_sec  = 0;
    sp.sched_ss_init_budget.tv_nsec = 15000000L; /* 15 ms */
    sp.sched_ss_max_repl            = 4;
    if (SchedSet(0, 0, SCHED_SPORADIC, &sp) != 0) {
        perror("simplex-ai: SchedSet SCHED_SPORADIC");
    }

    /* 3. Open /dev/safety_gate and bind sealed neural policy weights */
    int fd_gate = -1;
    for (int i = 0; i < 40; ++i) {
        fd_gate = open(SIMPLEX_DEV_GATE, O_RDWR);
        if (fd_gate >= 0) break;
        usleep(50000);
    }
    if (fd_gate < 0 && !cli_escape) {
        perror("simplex-ai: open " SIMPLEX_DEV_GATE);
        return EXIT_FAILURE;
    }

    nn_policy_t pol;
    void *w_map = MAP_FAILED;
    int w_fd = shm_open(SIMPLEX_SHM_WEIGHT, O_RDONLY, 0);
    if (w_fd >= 0) {
        w_map = mmap(NULL, sizeof(nn_weights_t), PROT_READ, MAP_SHARED, w_fd, 0);
        close(w_fd);
    }
    if (w_map == MAP_FAILED || !nn_policy_bind_buffer(&pol, w_map, sizeof(nn_weights_t))) {
        nn_policy_init_default(&pol);
    }

    /* 4. Attach to supervisor heartbeat SHM (and optional QNX HAM if compiled with -DSIMPLEX_USE_QNX_HAM) */
    ai_hb_shm_t *hb = NULL;
    if (!cli_escape) {
        int hb_fd = shm_open(SIMPLEX_SHM_AI_HB, O_RDWR, 0);
        if (hb_fd >= 0) {
            void *p = mmap(NULL, sizeof(ai_hb_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, hb_fd, 0);
            close(hb_fd);
            if (p != MAP_FAILED) {
                hb = (ai_hb_shm_t *)p;
            }
        }
    }

    bool ham_ok = false;
#ifdef SIMPLEX_USE_QNX_HAM
    if (!cli_escape && ham_connect(0) == 0) {
        ham_entity_t *ehdl = ham_attach_self("simplex_ai", 100000000ULL /* 100 ms */, 3, 2, 0);
        if (ehdl != NULL) {
            ham_condition_t *chdl_hb = ham_condition(ehdl, CONDHBEATMISSEDHIGH, "ai_hang", 0);
            if (chdl_hb != NULL) {
                ham_action_restart(chdl_hb, "restart_ai_hang", "/usr/bin/simplex-ai",
                                   HREARMAFTERRESTART);
            }
            ham_condition_t *chdl_death = ham_condition(ehdl, CONDDEATH, "ai_death", 0);
            if (chdl_death != NULL) {
                ham_action_restart(chdl_death, "restart_ai_death", "/usr/bin/simplex-ai",
                                   HREARMAFTERRESTART);
            }
            ham_ok = true;
        }
    }
#endif

    /* 5. Lock down kernel abilities and drop to unprivileged UID 2002 / GID 2002 */
    drop_privileges_and_abilities();

    if (cli_escape) {
        int rc = run_security_escape_probe(fd_gate);
        if (fd_gate >= 0) close(fd_gate);
        return rc;
    }

    fprintf(stdout, "[simplex-ai] Sandboxed UID=%d CPU=1 SCHED_SPORADIC(15/8) Watchdog=%s\n",
            (int)getuid(), (ham_ok || hb != NULL) ? "active" : "standalone");
    fflush(stdout);

    uint64_t seq = 1;
    struct timespec sleep_2ms = { .tv_sec = 0, .tv_nsec = 2000000L }; /* ~500 Hz */

    while (g_running) {
        /* F4: Intentional infinite-loop hang freezes inference AND heartbeats */
        if (g_fault_hang) {
            volatile uint64_t spin = 0;
            while (g_running) {
                spin++;
            }
            break;
        }

        plant_state_t ps;
        memset(&ps, 0, sizeof(ps));
        if (devctl(fd_gate, DCMD_GATE_GET_STATE, &ps, sizeof(ps), NULL) != EOK) {
            nanosleep(&sleep_2ms, NULL);
            continue;
        }

        double tau[2];
        if (g_fault_nan > 0) {
            /* F3: Hallucinated NaN + 500 N*m torque spike */
            tau[0] = NAN;
            tau[1] = 500.0;
            g_fault_nan--;
        } else {
            nn_policy_infer(&pol, ps.q, ps.qd, ps.target_q, ps.human_pos, tau);
        }

        torque_cmd_t cmd;
        cmd.seq              = seq++;
        cmd.timestamp_cycles = ClockCycles();
        cmd.tau[0]           = tau[0];
        cmd.tau[1]           = tau[1];
        cmd.flags            = (g_fault_nan > 0) ? CTL_FAULT_F3_NAN : 0u;
        cmd.reserved         = 0u;

        devctl(fd_gate, DCMD_GATE_PROPOSE_AI, &cmd, sizeof(cmd), NULL);

        /* Heartbeat ONLY after a genuine completed inference + IPC cycle */
        if (hb != NULL) {
            atomic_store_explicit(&hb->last_hb_cycles, ClockCycles(), memory_order_release);
        }
#ifdef SIMPLEX_USE_QNX_HAM
        if (ham_ok) {
            ham_heartbeat();
        }
#endif

        nanosleep(&sleep_2ms, NULL);
    }

#ifdef SIMPLEX_USE_QNX_HAM
    if (ham_ok) {
        ham_disconnect(0);
    }
#endif
    if (hb != NULL) {
        munmap(hb, sizeof(*hb));
    }
    if (w_map != MAP_FAILED) {
        munmap(w_map, sizeof(nn_weights_t));
    }
    close(fd_gate);
    return EXIT_SUCCESS;
}
