#ifndef _QNX_SOURCE
#define _QNX_SOURCE
#endif
#include "../common/ipc_proto.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

static pid_t get_ai_worker_pid(void) {
    int fd = shm_open("/simplex_ai_hb", O_RDONLY, 0);
    if (fd < 0) return -1;
    struct {
        atomic_uint_fast64_t last_hb_cycles;
        atomic_uint_fast32_t worker_pid;
    } *hb = mmap(NULL, 16, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (hb == MAP_FAILED) return -1;
    pid_t pid = (pid_t)atomic_load_explicit(&hb->worker_pid, memory_order_acquire);
    munmap(hb, 16);
    return (pid > 1) ? pid : -1;
}

static int signal_ai_worker(int sig) {
    pid_t pid = get_ai_worker_pid();
    if (pid > 1) {
        return kill(pid, sig);
    }
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "slay -s %d simplex-ai", sig);
    return (system(cmd) == 0) ? 0 : -1;
}

static void usage(void) {
    fprintf(stderr,
        "Usage:\n"
        "  simplex-ctl target <q1> <q2>\n"
        "  simplex-ctl human <hx> <hy>\n"
        "  simplex-ctl fault <f2-human|f3-nan|f4-hang|f5-kill-flood|f6-escape|clear>\n"
        "  simplex-ctl status\n");
}

static int send_gate_ctl(const ctl_cmd_t *ctl) {
    int fd = open(SIMPLEX_DEV_GATE, O_RDWR);
    if (fd < 0) {
        perror("simplex-ctl: open " SIMPLEX_DEV_GATE);
        return -1;
    }
    ctl_cmd_t copy = *ctl;
    int rc = devctl(fd, DCMD_GATE_CTL, &copy, sizeof(copy), NULL);
    close(fd);
    return (rc == EOK) ? 0 : -1;
}

static int print_status(void) {
    int shm_fd = shm_open(SIMPLEX_SHM_TELEM, O_RDONLY, 0);
    if (shm_fd < 0) {
        perror("simplex-ctl: shm_open");
        return EXIT_FAILURE;
    }
    const telem_shm_t *shm = (const telem_shm_t *)mmap(
        NULL, sizeof(telem_shm_t), PROT_READ, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (shm == MAP_FAILED) {
        perror("simplex-ctl: mmap");
        return EXIT_FAILURE;
    }

    telem_sample_t s;
    memset(&s, 0, sizeof(s));
    uint64_t max_jit = 0, cps = 1;
    for (int tries = 0; tries < 8; ++tries) {
        uint64_t s1 = atomic_load_explicit(&shm->write_seq, memory_order_acquire);
        if (s1 & 1u) continue;
        uint64_t total = shm->total_ticks;
        if (total == 0) {
            munmap((void *)shm, sizeof(*shm));
            printf("{\"status\":\"initializing\"}\n");
            return EXIT_SUCCESS;
        }
        s       = shm->ring[(total - 1u) % TELEM_RING_SIZE];
        max_jit = shm->max_jitter_us;
        cps     = shm->cycles_per_sec;
        uint64_t s2 = atomic_load_explicit(&shm->write_seq, memory_order_acquire);
        if (s1 == s2) break;
    }

    printf(
        "{\"tick\":%llu,\"state\":%u,\"fault_mask\":%u,\"barrier_h\":%.6f,"
        "\"period_us\":%.2f,\"exec_us\":%.2f,\"switch_us\":%.2f,"
        "\"max_jitter_us\":%llu,\"missed_ticks\":%u,\"ai_respawns\":%u,"
        "\"sec_denials\":%u,\"ee\":[%.4f,%.4f],\"human\":[%.4f,%.4f]}\n",
        (unsigned long long)s.tick, s.state, s.fault_mask, s.barrier_h,
        simplex_cycles_to_us(s.cycles_period, cps),
        simplex_cycles_to_us(s.cycles_exec, cps),
        simplex_cycles_to_us(s.cycles_switch, cps),
        (unsigned long long)max_jit,
        s.missed_ticks, s.ai_respawns, s.sec_denials,
        s.ee_pos[0], s.ee_pos[1], s.human_pos[0], s.human_pos[1]);

    munmap((void *)shm, sizeof(*shm));
    return EXIT_SUCCESS;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        usage();
        return EXIT_FAILURE;
    }

    if (strcmp(argv[1], "status") == 0) {
        return print_status();
    }

    if (strcmp(argv[1], "target") == 0 && argc == 4) {
        ctl_cmd_t ctl = {
            .cmd_type   = CTL_CMD_SET_TARGET,
            .fault_code = 0,
            .arg0       = strtod(argv[2], NULL),
            .arg1       = strtod(argv[3], NULL)
        };
        return (send_gate_ctl(&ctl) == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    if (strcmp(argv[1], "human") == 0 && argc == 4) {
        ctl_cmd_t ctl = {
            .cmd_type   = CTL_CMD_SET_HUMAN,
            .fault_code = 0,
            .arg0       = strtod(argv[2], NULL),
            .arg1       = strtod(argv[3], NULL)
        };
        return (send_gate_ctl(&ctl) == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    if (strcmp(argv[1], "fault") == 0 && argc == 3) {
        const char *f = argv[2];
        if (strcmp(f, "f2-human") == 0) {
            ctl_cmd_t ctl = { .cmd_type = CTL_CMD_SET_HUMAN, .fault_code = CTL_FAULT_F2_HUMAN, .arg0 = 0.65, .arg1 = 0.25 };
            return (send_gate_ctl(&ctl) == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
        } else if (strcmp(f, "f3-nan") == 0) {
            return (signal_ai_worker(SIGUSR1) == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
        } else if (strcmp(f, "f4-hang") == 0) {
            return (signal_ai_worker(SIGUSR2) == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
        } else if (strcmp(f, "f5-kill-flood") == 0) {
            /* Kill AI worker ONLY (leave supervisor alive to respawn) + launch 3 busy-spin CPU hogs on CPUs 1-3 */
            if (signal_ai_worker(SIGKILL) != 0) {
                return EXIT_FAILURE;
            }
            int rc = system(
                "for c in 1 2 3; do "
                "  on -C $c -p 20 sh -c 'i=0; while [ $i -lt 400000 ]; do i=$((i+1)); done' >/dev/null 2>&1 & "
                "done");
            return (rc == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
        } else if (strcmp(f, "f6-escape") == 0) {
            return (system("PATH=/data/simplexrt/bin:$PATH simplex-ai --fault-escape") == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
        } else if (strcmp(f, "clear") == 0) {
            ctl_cmd_t h = { .cmd_type = CTL_CMD_SET_HUMAN, .fault_code = CTL_FAULT_CLEAR, .arg0 = 1.5, .arg1 = 1.5 };
            ctl_cmd_t r = { .cmd_type = CTL_CMD_RESET_STATS, .fault_code = 0, .arg0 = 0.0, .arg1 = 0.0 };
            send_gate_ctl(&h);
            send_gate_ctl(&r);
            return EXIT_SUCCESS;
        }
    }

    usage();
    return EXIT_FAILURE;
}
