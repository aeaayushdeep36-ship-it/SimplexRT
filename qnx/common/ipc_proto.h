#ifndef SIMPLEXRT_IPC_PROTO_H
#define SIMPLEXRT_IPC_PROTO_H

#include <devctl.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/neutrino.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIMPLEX_DEV_PLANT       "/dev/robot_hw"
#define SIMPLEX_DEV_GATE        "/dev/safety_gate"
#define SIMPLEX_SHM_TELEM       "/simplex_telem"
#define SIMPLEX_SHM_WEIGHT      "/simplex_weights"

#define SIMPLEX_UID_GATE        1000
#define SIMPLEX_GID_PLANT       1001
#define SIMPLEX_UID_AI          2002
#define SIMPLEX_GID_AI          2002
#define SIMPLEX_UID_TELEM       2003
#define SIMPLEX_GID_TELEM       2003

#define PULSE_CODE_TICK_1KHZ    (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_CODE_WD_2MS       (_PULSE_CODE_MINAVAIL + 2)

/* Control command types for DCMD_GATE_CTL / DCMD_PLANT_SET_SCENE */
enum {
    CTL_CMD_SET_TARGET        = 1,
    CTL_CMD_SET_HUMAN         = 2,
    CTL_CMD_INJECT_FAULT      = 3,
    CTL_CMD_RESET_STATS       = 4,
    CTL_CMD_REPORT_SEC_DENIAL = 5
};

/* Fault injection codes */
enum {
    CTL_FAULT_CLEAR      = 0,
    CTL_FAULT_F2_HUMAN   = 2,
    CTL_FAULT_F3_NAN     = 3,
    CTL_FAULT_F4_HANG    = 4,
    CTL_FAULT_F5_KILL    = 5,
    CTL_FAULT_F6_ESCAPE  = 6
};

/* Plant state returned by /dev/robot_hw and mirrored by /dev/safety_gate */
typedef struct {
    uint64_t tick;
    uint64_t timestamp_cycles;
    double   q[2];
    double   qd[2];
    double   target_q[2];
    double   human_pos[2];      /* (hx, hy) */
    double   last_torque[2];
    uint32_t watchdog_tripped;
    uint32_t reserved;
} plant_state_t;

/* Torque command sent to /dev/robot_hw (from gate) or /dev/safety_gate (from AI) */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_cycles;
    double   tau[2];
    uint32_t flags;             /* optional diagnostic/fault tags */
    uint32_t reserved;
} torque_cmd_t;

/* Control / Fault Injection command from simplex_ctl or telem_bridge */
typedef struct {
    uint32_t cmd_type;          /* CTL_CMD_* */
    uint32_t fault_code;        /* CTL_FAULT_* */
    double   arg0;
    double   arg1;
} ctl_cmd_t;

/* QNX devctl() command codes */
#define DCMD_PLANT_GET_STATE    __DIOF(_DCMD_MISC, 1, plant_state_t)
#define DCMD_PLANT_SET_TORQUE   __DIOT(_DCMD_MISC, 2, torque_cmd_t)
#define DCMD_PLANT_SET_SCENE    __DIOT(_DCMD_MISC, 3, ctl_cmd_t)

#define DCMD_GATE_PROPOSE_AI    __DIOT(_DCMD_MISC, 10, torque_cmd_t)
#define DCMD_GATE_GET_STATE     __DIOF(_DCMD_MISC, 11, plant_state_t)
#define DCMD_GATE_CTL           __DIOT(_DCMD_MISC, 12, ctl_cmd_t)

/* Lock-free Seqlock Telemetry Record in /dev/shmem/simplex_telem */
#define TELEM_RING_SIZE         1024u  /* 1 second of 1 kHz history */
#define TELEM_HIST_BINS         64u    /* 0..63 buckets (10 us per bin) */

typedef struct {
    uint64_t tick;
    uint64_t cycles_period;     /* actual interval between 1 kHz ticks (TSC cycles) */
    uint64_t cycles_exec;       /* gate execution time per tick (TSC cycles) */
    uint64_t cycles_switch;     /* measured fault-to-fallback switch latency (cycles) */
    double   q[2];
    double   qd[2];
    double   ee_pos[2];
    double   human_pos[2];
    double   target_q[2];
    double   tau_ai[2];
    double   tau_out[2];
    double   barrier_h;
    uint32_t state;             /* simplex_state_t */
    uint32_t fault_mask;        /* fault_mask_t */
    uint32_t missed_ticks;      /* count of ticks where period > 1.5 ms */
    uint32_t ai_respawns;       /* incremented when HAM restarts AI */
    uint32_t sec_denials;       /* count of verified EACCES/EPERM denials */
    uint32_t reserved;
} telem_sample_t;

typedef struct {
    atomic_uint_fast64_t write_seq;       /* odd while writing, even when stable */
    uint64_t             cycles_per_sec;  /* from SYSPAGE_ENTRY(qtime)->cycles_per_sec */
    uint64_t             jitter_hist_us[TELEM_HIST_BINS];
    uint64_t             max_jitter_us;
    uint64_t             total_ticks;
    uint64_t             total_missed_ticks;
    telem_sample_t       ring[TELEM_RING_SIZE];
} telem_shm_t;

static inline double simplex_cycles_to_us(uint64_t cycles, uint64_t cps) {
    if (cps == 0) return 0.0;
    return ((double)cycles * 1e6) / (double)cps;
}

static inline double simplex_cycles_to_ms(uint64_t cycles, uint64_t cps) {
    if (cps == 0) return 0.0;
    return ((double)cycles * 1e3) / (double)cps;
}

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_IPC_PROTO_H */
