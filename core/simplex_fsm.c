#include "simplex_fsm.h"
#include "cbf_filter.h"
#include "fallback_ctrl.h"
#include "kinematics.h"
#include <math.h>
#include <stddef.h>

void simplex_fsm_init(simplex_fsm_t *fsm) {
    fsm->state            = STATE_FALLBACK;
    fsm->fault_mask       = FAULT_AI_DISCONNECTED;
    fsm->reentry_ok_ticks = 0u;
    fsm->blend_ticks_rem  = 0u;
    fsm->last_barrier_h   = 0.0;
}

static bool inputs_finite(const simplex_input_t *in) {
    return isfinite(in->q[0]) && isfinite(in->q[1]) &&
           isfinite(in->qd[0]) && isfinite(in->qd[1]) &&
           isfinite(in->human_pos[0]) && isfinite(in->human_pos[1]);
}

/* Filter fallback torque through the ECBF; fall back to braking if infeasible */
static void compute_safe_fallback(const simplex_input_t *in, double out_tau[2]) {
    double u_fb[2];
    fallback_compute_torque(in->q, in->qd, in->human_pos, u_fb);

    cbf_result_t cbf_fb;
    cbf_filter_apply(in->q, in->qd, in->human_pos, u_fb, &cbf_fb);
    if (!cbf_fb.infeasible &&
        cbf_fb.dist_ee >= CBF_R_CRIT &&
        cbf_fb.dist_elbow >= CBF_R_CRIT) {
        out_tau[0] = cbf_fb.tau_safe[0];
        out_tau[1] = cbf_fb.tau_safe[1];
    } else {
        fallback_estop_torque(in->q, in->qd, out_tau);
    }
}

static uint32_t evaluate_faults(const simplex_input_t *in,
                                double dist_ee, double dist_elbow) {
    uint32_t mask = FAULT_NONE;

    if (!in->ai_connected) {
        mask |= FAULT_AI_DISCONNECTED;
    }
    if (in->proposal_age_ms > SIMPLEX_STALE_LIMIT_MS) {
        mask |= FAULT_AI_STALE;
    }
    if (!isfinite(in->tau_ai[0]) || !isfinite(in->tau_ai[1])) {
        mask |= FAULT_AI_NAN_INF;
    } else {
        if (fabs(in->tau_ai[0]) > SIMPLEX_TORQUE_BOUND_FACTOR * COBOT_TAU1_MAX ||
            fabs(in->tau_ai[1]) > SIMPLEX_TORQUE_BOUND_FACTOR * COBOT_TAU2_MAX) {
            mask |= FAULT_AI_TORQUE_BOUNDS;
        }
    }
    if (dist_ee < CBF_R_CRIT || dist_elbow < CBF_R_CRIT) {
        mask |= FAULT_INNER_BREACH;
    }
    if (in->q[0] < COBOT_Q1_MIN - 1e-3 || in->q[0] > COBOT_Q1_MAX + 1e-3 ||
        in->q[1] < COBOT_Q2_MIN - 1e-3 || in->q[1] > COBOT_Q2_MAX + 1e-3 ||
        fabs(in->qd[0]) > COBOT_QD1_MAX + 1e-3 ||
        fabs(in->qd[1]) > COBOT_QD2_MAX + 1e-3) {
        mask |= FAULT_JOINT_LIMIT;
    }

    return mask;
}

void simplex_fsm_step(simplex_fsm_t *fsm, const simplex_input_t *in, simplex_output_t *out) {
    const simplex_state_t prev = fsm->state;
    out->prev_state = prev;

    /* Critical hardware/plant failure or non-finite plant state latches STATE_ESTOP */
    if (in->plant_estop || fsm->state == STATE_ESTOP || !inputs_finite(in)) {
        if (inputs_finite(in)) {
            fallback_estop_torque(in->q, in->qd, out->tau_out);
            out->barrier_h = cbf_compute_barrier(in->q, in->human_pos, NULL, NULL);
        } else {
            out->tau_out[0] = 0.0;
            out->tau_out[1] = 0.0;
            out->barrier_h  = -1.0;
        }
        fsm->state            = STATE_ESTOP;
        fsm->fault_mask       = FAULT_PLANT_ESTOP;
        fsm->reentry_ok_ticks = 0u;
        fsm->blend_ticks_rem  = 0u;
        fsm->last_barrier_h   = out->barrier_h;
        out->state            = fsm->state;
        out->fault_mask       = fsm->fault_mask;
        out->state_changed    = (fsm->state != prev);
        return;
    }

    double dist_ee = 0.0, dist_elbow = 0.0;
    const double barrier_h = cbf_compute_barrier(in->q, in->human_pos, &dist_ee, &dist_elbow);
    fsm->last_barrier_h = barrier_h;
    out->barrier_h      = barrier_h;

    uint32_t faults = evaluate_faults(in, dist_ee, dist_elbow);
    double u_fb_safe[2];
    compute_safe_fallback(in, u_fb_safe);

    /* Any hard fault forces immediate Tier 2 ECBF-filtered Fallback */
    if (faults != FAULT_NONE) {
        fsm->state            = STATE_FALLBACK;
        fsm->fault_mask       = faults;
        fsm->reentry_ok_ticks = 0u;
        fsm->blend_ticks_rem  = 0u;
        out->tau_out[0]       = u_fb_safe[0];
        out->tau_out[1]       = u_fb_safe[1];
        out->state            = fsm->state;
        out->fault_mask       = fsm->fault_mask;
        out->state_changed    = (fsm->state != prev);
        return;
    }

    /* Hysteresis Safe Re-Entry Protocol when recovering from FALLBACK */
    if (fsm->state == STATE_FALLBACK) {
        const double qd_norm = sqrt(in->qd[0] * in->qd[0] + in->qd[1] * in->qd[1]);
        const bool cond_clear = (barrier_h > SIMPLEX_REENTRY_H_MIN);
        const bool cond_calm  = (qd_norm < SIMPLEX_REENTRY_QD_MAX);

        if (cond_clear && cond_calm) {
            fsm->reentry_ok_ticks++;
        } else {
            fsm->reentry_ok_ticks = 0u;
        }

        if (fsm->reentry_ok_ticks < SIMPLEX_REENTRY_TICKS) {
            fsm->state         = STATE_FALLBACK;
            fsm->fault_mask    = FAULT_NONE;
            out->tau_out[0]    = u_fb_safe[0];
            out->tau_out[1]    = u_fb_safe[1];
            out->state         = fsm->state;
            out->fault_mask    = fsm->fault_mask;
            out->state_changed = (fsm->state != prev);
            return;
        }

        /* Re-entry granted: begin 100 ms bumpless blending ramp */
        fsm->reentry_ok_ticks = 0u;
        fsm->blend_ticks_rem  = SIMPLEX_BLEND_TICKS;
    }

    /* Candidate torque (with bumpless ramp immediately after re-entry) */
    double tau_cand[2] = { in->tau_ai[0], in->tau_ai[1] };
    if (fsm->blend_ticks_rem > 0u) {
        const double beta = 1.0 - ((double)fsm->blend_ticks_rem / (double)SIMPLEX_BLEND_TICKS);
        tau_cand[0] = (1.0 - beta) * u_fb_safe[0] + beta * in->tau_ai[0];
        tau_cand[1] = (1.0 - beta) * u_fb_safe[1] + beta * in->tau_ai[1];
        fsm->blend_ticks_rem--;
    }

    /* Run 2nd-order ECBF Safety Filter */
    cbf_result_t cbf;
    cbf_filter_apply(in->q, in->qd, in->human_pos, tau_cand, &cbf);
    out->barrier_h      = cbf.barrier_h;
    fsm->last_barrier_h = cbf.barrier_h;

    if (cbf.infeasible || !isfinite(cbf.tau_safe[0]) || !isfinite(cbf.tau_safe[1])) {
        fsm->state            = STATE_FALLBACK;
        fsm->fault_mask       = FAULT_CBF_INFEASIBLE;
        fsm->reentry_ok_ticks = 0u;
        fsm->blend_ticks_rem  = 0u;
        out->tau_out[0]       = u_fb_safe[0];
        out->tau_out[1]       = u_fb_safe[1];
    } else if (cbf.shield_active) {
        fsm->state            = STATE_CBF_SHIELD;
        fsm->fault_mask       = FAULT_NONE;
        out->tau_out[0]       = cbf.tau_safe[0];
        out->tau_out[1]       = cbf.tau_safe[1];
    } else {
        fsm->state            = STATE_AI_NOMINAL;
        fsm->fault_mask       = FAULT_NONE;
        out->tau_out[0]       = cbf.tau_safe[0];
        out->tau_out[1]       = cbf.tau_safe[1];
    }

    out->state         = fsm->state;
    out->fault_mask    = fsm->fault_mask;
    out->state_changed = (fsm->state != prev);
}
