#ifndef _QNX_SOURCE
#define _QNX_SOURCE
#endif
#include "../common/ipc_proto.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define TELEM_PORT      9001
#define CMD_PORT        9002
#define MAX_CLIENTS     8

static volatile sig_atomic_t g_running = 1;
static void on_sig(int s) { (void)s; g_running = 0; }

static int make_listen_socket(uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    if (listen(fd, 8) < 0) {
        close(fd);
        return -1;
    }
    fcntl(fd, F_SETFL, O_NONBLOCK);
    return fd;
}

static double json_safe(double v) {
    return __builtin_isfinite(v) ? v : 0.0;
}

static bool read_latest_telem(const telem_shm_t *shm, telem_sample_t *sample_out,
                              uint64_t hist_out[TELEM_HIST_BINS],
                              uint64_t *max_jit_out, uint64_t *cps_out) {
    for (int tries = 0; tries < 8; ++tries) {
        uint64_t s1 = atomic_load_explicit(&shm->write_seq, memory_order_acquire);
        if (s1 & 1u) continue;
        uint64_t total = shm->total_ticks;
        if (total == 0) return false;
        *sample_out  = shm->ring[(total - 1u) % TELEM_RING_SIZE];
        memcpy(hist_out, shm->jitter_hist_us, sizeof(uint64_t) * TELEM_HIST_BINS);
        *max_jit_out = shm->max_jitter_us;
        *cps_out     = shm->cycles_per_sec;
        uint64_t s2  = atomic_load_explicit(&shm->write_seq, memory_order_acquire);
        if (s1 == s2) return true;
    }
    return false;
}

static const char *ALLOWED_FAULTS[] = {
    "f2-human", "f3-nan", "f4-hang", "f5-kill-flood", "f6-escape", "clear", NULL
};

static void handle_cmd_line(int fd_gate, const char *line) {
    double a0 = 0.0, a1 = 0.0;
    char fault_name[32] = {0};

    if (sscanf(line, "HUMAN %lf %lf", &a0, &a1) == 2) {
        ctl_cmd_t ctl = { .cmd_type = CTL_CMD_SET_HUMAN, .fault_code = 0, .arg0 = a0, .arg1 = a1 };
        devctl(fd_gate, DCMD_GATE_CTL, &ctl, sizeof(ctl), NULL);
    } else if (sscanf(line, "TARGET %lf %lf", &a0, &a1) == 2) {
        ctl_cmd_t ctl = { .cmd_type = CTL_CMD_SET_TARGET, .fault_code = 0, .arg0 = a0, .arg1 = a1 };
        devctl(fd_gate, DCMD_GATE_CTL, &ctl, sizeof(ctl), NULL);
    } else if (strncmp(line, "RESET", 5) == 0) {
        ctl_cmd_t ctl = { .cmd_type = CTL_CMD_RESET_STATS, .fault_code = 0, .arg0 = 0.0, .arg1 = 0.0 };
        devctl(fd_gate, DCMD_GATE_CTL, &ctl, sizeof(ctl), NULL);
    } else if (sscanf(line, "FAULT %31s", fault_name) == 1) {
        const char *matched = NULL;
        for (int i = 0; ALLOWED_FAULTS[i] != NULL; ++i) {
            if (strcmp(fault_name, ALLOWED_FAULTS[i]) == 0) {
                matched = ALLOWED_FAULTS[i];
                break;
            }
        }
        if (matched != NULL) {
            extern char **environ;
            pid_t child = -1;
            char *const argv_ctl[] = {
                "/data/simplexrt/bin/simplex-ctl",
                "fault",
                (char *)matched,
                NULL
            };
            (void)posix_spawn(&child, argv_ctl[0], NULL, NULL, argv_ctl, environ);
        }
    }
}

int main(void) {
    signal(SIGINT,  on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    /* Pin to CPU 3 (off CPU 0), SCHED_OTHER prio 10 */
    unsigned runmask = 0x08u;
    ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET, &runmask);
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 10;
    sched_setscheduler(0, SCHED_OTHER, &sp);

    /* Map /dev/shmem/simplex_telem read-only */
    int shm_fd = -1;
    for (int i = 0; i < 40; ++i) {
        shm_fd = shm_open(SIMPLEX_SHM_TELEM, O_RDONLY, 0);
        if (shm_fd >= 0) break;
        usleep(50000);
    }
    if (shm_fd < 0) {
        perror("simplex-telem: shm_open");
        return EXIT_FAILURE;
    }
    const telem_shm_t *shm = (const telem_shm_t *)mmap(
        NULL, sizeof(telem_shm_t), PROT_READ, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (shm == MAP_FAILED) {
        perror("simplex-telem: mmap");
        return EXIT_FAILURE;
    }

    int fd_gate = open(SIMPLEX_DEV_GATE, O_RDWR);

    int srv_telem = make_listen_socket(TELEM_PORT);
    int srv_cmd   = make_listen_socket(CMD_PORT);
    if (srv_telem < 0 || srv_cmd < 0) {
        perror("simplex-telem: listen socket");
        return EXIT_FAILURE;
    }

    int clients[MAX_CLIENTS];
    for (int i = 0; i < MAX_CLIENTS; ++i) clients[i] = -1;

    fprintf(stdout, "[simplex-telem] Streaming 50 Hz JSON on TCP:%d, cmd on TCP:%d\n",
            TELEM_PORT, CMD_PORT);
    fflush(stdout);

    char json_buf[4096];
    struct timespec sleep_20ms = { .tv_sec = 0, .tv_nsec = 20000000L }; /* 50 Hz */

    while (g_running) {
        /* Accept new telemetry subscribers */
        int cfd = accept(srv_telem, NULL, NULL);
        if (cfd >= 0) {
            fcntl(cfd, F_SETFL, O_NONBLOCK);
            bool added = false;
            for (int i = 0; i < MAX_CLIENTS; ++i) {
                if (clients[i] < 0) {
                    clients[i] = cfd;
                    added = true;
                    break;
                }
            }
            if (!added) close(cfd);
        }

        /* Accept and process all pending dashboard commands on port 9002 */
        for (int k = 0; k < 8; ++k) {
            int cmd_fd = accept(srv_cmd, NULL, NULL);
            if (cmd_fd < 0) break;
            char req[256];
            ssize_t n = recv(cmd_fd, req, sizeof(req) - 1, 0);
            if (n > 0) {
                req[n] = '\0';
                handle_cmd_line(fd_gate, req);
                const char *ok = "OK\n";
                (void)send(cmd_fd, ok, strlen(ok), 0);
            }
            close(cmd_fd);
        }

        telem_sample_t s;
        memset(&s, 0, sizeof(s));
        uint64_t hist[TELEM_HIST_BINS];
        uint64_t max_jit = 0, cps = 1;
        if (read_latest_telem(shm, &s, hist, &max_jit, &cps)) {
            const double period_us = simplex_cycles_to_us(s.cycles_period, cps);
            const double exec_us   = simplex_cycles_to_us(s.cycles_exec, cps);
            const double switch_us = simplex_cycles_to_us(s.cycles_switch, cps);

            int pos = snprintf(
                json_buf, sizeof(json_buf),
                "{\"tick\":%llu,\"period_us\":%.2f,\"exec_us\":%.2f,\"switch_us\":%.2f,"
                "\"max_jitter_us\":%llu,\"q\":[%.5f,%.5f],\"qd\":[%.5f,%.5f],"
                "\"ee\":[%.5f,%.5f],\"human\":[%.5f,%.5f],\"target\":[%.5f,%.5f],"
                "\"tau_ai\":[%.4f,%.4f],\"tau_out\":[%.4f,%.4f],\"barrier_h\":%.6f,"
                "\"state\":%u,\"fault_mask\":%u,\"missed_ticks\":%u,"
                "\"ai_respawns\":%u,\"sec_denials\":%u,\"jitter_hist\":[",
                (unsigned long long)s.tick, json_safe(period_us), json_safe(exec_us), json_safe(switch_us),
                (unsigned long long)max_jit,
                json_safe(s.q[0]), json_safe(s.q[1]), json_safe(s.qd[0]), json_safe(s.qd[1]),
                json_safe(s.ee_pos[0]), json_safe(s.ee_pos[1]), json_safe(s.human_pos[0]), json_safe(s.human_pos[1]),
                json_safe(s.target_q[0]), json_safe(s.target_q[1]),
                json_safe(s.tau_ai[0]), json_safe(s.tau_ai[1]), json_safe(s.tau_out[0]), json_safe(s.tau_out[1]),
                json_safe(s.barrier_h), s.state, s.fault_mask, s.missed_ticks,
                s.ai_respawns, s.sec_denials);

            for (uint32_t i = 0; i < TELEM_HIST_BINS && pos < (int)sizeof(json_buf) - 32; ++i) {
                pos += snprintf(json_buf + pos, sizeof(json_buf) - (size_t)pos,
                                "%s%llu", (i == 0) ? "" : ",", (unsigned long long)hist[i]);
            }
            pos += snprintf(json_buf + pos, sizeof(json_buf) - (size_t)pos, "]}\n");

            for (int i = 0; i < MAX_CLIENTS; ++i) {
                if (clients[i] >= 0) {
                    ssize_t sent = send(clients[i], json_buf, (size_t)pos, MSG_NOSIGNAL);
                    if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                        close(clients[i]);
                        clients[i] = -1;
                    }
                }
            }
        }

        nanosleep(&sleep_20ms, NULL);
    }

    for (int i = 0; i < MAX_CLIENTS; ++i) {
        if (clients[i] >= 0) close(clients[i]);
    }
    close(srv_telem);
    close(srv_cmd);
    if (fd_gate >= 0) close(fd_gate);
    munmap((void *)shm, sizeof(*shm));
    return EXIT_SUCCESS;
}
