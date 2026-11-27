#ifndef SIMPLEXRT_SIMPLEX_FSM_H
#define SIMPLEXRT_SIMPLEX_FSM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STATE_AI_NOMINAL  = 0,  /* Tier 0: AI torque verified & passed directly */
    STATE_CBF_SHIELD  = 1,  /* Tier 1: AI alive, torque modified by ECBF projection */
    STATE_FALLBACK    = 2,  /* Tier 2: Hard fault -> verified PD+Gravity fallback */
    STATE_ESTOP       = 3   /* Critical hardware/plant failure -> max braking torque */
} simplex_state_t;

typedef enum {
    FAULT_NONE             = 0,
    FAULT_AI_STALE         = (1u << 0),  /* proposal age > 5 ms */
    FAULT_AI_NAN_INF       = (1u << 1),  /* !isfinite(tau1) || !isfinite(tau2) */
    FAULT_AI_TORQUE_BOUNDS = (1u << 2),  /* |tau| > 1.05 * tau_max */
    FAULT_CBF_INFEASIBLE   = (1u << 3),  /* barrier unprojectable / saturated */
    FAULT_INNER_BREACH     = (1u << 4),  /* ||p_ee - p_h|| < r_crit (0.16 m) */
    FAULT_JOINT_LIMIT      = (1u << 5),  /* joint position or velocity exceeded */
    FAULT_AI_DISCONNECTED  = (1u << 6)   /* AI process died / pulse disconnect */
} fault_mask_t;

#define SIMPLEX_STALE_LIMIT_MS      5.0    /* > 5 ms AI silence -> FALLBACK */
#define SIMPLEX_TORQUE_BOUND_FACTOR 1.05
#define SIMPLEX_REENTRY_TICKS       200u   /* 200 ms continuous clean hysteresis */
#define SIMPLEX_BLEND_TICKS         100u   /* 100 ms bumpless handback ramp */
#define SIMPLEX_REENTRY_H_MIN       0.04   /* m^2 barrier clearance */
#define SIMPLEX_REENTRY_QD_MAX      0.8    /* rad/s joint velocity norm */
#define SIMPLEX_REENTRY_TAU_DIFF    6.0    /* N*m bumpless transfer threshold */

typedef struct {
    simplex_state_t state;
    uint32_t        fault_mask;
    uint32_t        reentry_ok_ticks;
    uint32_t        blend_ticks_rem;
    double          last_barrier_h;
} simplex_fsm_t;

typedef struct {
    double   q[2];
    double   qd[2];
    double   human_pos[2];
    double   tau_ai[2];
    double   proposal_age_ms;
    bool     ai_connected;
    bool     plant_estop;
} simplex_input_t;

typedef struct {
    double          tau_out[2];
    double          barrier_h;
    simplex_state_t prev_state;
    simplex_state_t state;
    uint32_t        fault_mask;
    bool            state_changed;
} simplex_output_t;

void simplex_fsm_init(simplex_fsm_t *fsm);
void simplex_fsm_step(simplex_fsm_t *fsm, const simplex_input_t *in, simplex_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_SIMPLEX_FSM_H */
