#include "../core/kinematics.h"
#include "../core/cbf_filter.h"
#include "../core/fallback_ctrl.h"
#include "../core/simplex_fsm.h"
#include "../core/nn_policy.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int g_failures = 0;

#define CHECK(cond, msg) do {                                      \
    if (!(cond)) {                                                 \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        g_failures++;                                              \
    } else {                                                       \
        printf("PASS: %s\n", msg);                                 \
    }                                                              \
} while (0)

static void test_kinematics_and_rk4(void) {
    /* 1. Forward kinematics at q = [0, 0] -> ee = [l1 + l2, 0] */
    double q[2] = { 0.0, 0.0 };
    double ee[2], el[2];
    cobot_fk_ee(q, ee);
    cobot_fk_elbow(q, el);
    CHECK(fabs(ee[0] - (COBOT_L1 + COBOT_L2)) < 1e-9 && fabs(ee[1]) < 1e-9,
          "FK end-effector at q=[0,0]");
    CHECK(fabs(el[0] - COBOT_L1) < 1e-9 && fabs(el[1]) < 1e-9,
          "FK elbow at q=[0,0]");

    /* 2. Energy dissipation with zero torque and viscous damping (strict per-step monotonicity) */
    double q_dyn[2]  = { 0.4, -0.3 };
    double qd_dyn[2] = { 0.5, -0.4 };
    double u_zero[2] = { 0.0,  0.0 };
    const double e0 = cobot_total_energy(q_dyn, qd_dyn);
    double e_prev = e0;
    bool mono_ok = true;
    for (int i = 0; i < 1000; ++i) {
        cobot_rk4_step(q_dyn, qd_dyn, u_zero, COBOT_DT);
        double e_cur = cobot_total_energy(q_dyn, qd_dyn);
        if (!isfinite(e_cur) || e_cur > e_prev + 1e-9) {
            mono_ok = false;
        }
        e_prev = e_cur;
    }
    CHECK(mono_ok && e_prev < e0 - 0.01,
          "RK4 mechanical energy monotonically dissipates under passive damping");
}

static void test_fallback_convergence(void) {
    double q[2]  = { 0.8, 1.0 };
    double qd[2] = { 1.5, -1.2 };
    const double human[2] = { 2.0, 2.0 }; /* far away */
    for (int i = 0; i < 3000; ++i) {
        double u[2];
        fallback_compute_torque(q, qd, human, u);
        cobot_rk4_step(q, qd, u, COBOT_DT);
    }
    const double err = hypot(q[0] - FB_HOME_Q1, q[1] - FB_HOME_Q2);
    CHECK(err < 0.05 && hypot(qd[0], qd[1]) < 0.05,
          "Fallback PD+Gravity converges to safe home pose");
}

static void test_cbf_safety_invariant(void) {
    /* Drive arm aggressively toward a human hand placed in workspace */
    double q[2]  = { -0.4, 0.2 };
    double qd[2] = {  0.0, 0.0 };
    const double target[2] = { 0.7, 0.2 };
    const double human[2]  = { 0.72, 0.22 }; /* directly along path */

    nn_policy_t pol;
    nn_policy_init_default(&pol);

    double min_dist = 1e9;
    int shield_ticks = 0;

    for (int i = 0; i < 2000; ++i) {
        double tau_ai[2];
        nn_policy_infer(&pol, q, qd, target, human, tau_ai);

        cbf_result_t cbf;
        cbf_filter_apply(q, qd, human, tau_ai, &cbf);
        if (cbf.shield_active) shield_ticks++;

        double u_apply[2];
        if (cbf.infeasible) {
            fallback_compute_torque(q, qd, human, u_apply);
        } else {
            u_apply[0] = cbf.tau_safe[0];
            u_apply[1] = cbf.tau_safe[1];
        }
        cobot_rk4_step(q, qd, u_apply, COBOT_DT);

        double d_ee = 0.0, d_el = 0.0;
        cbf_compute_barrier(q, human, &d_ee, &d_el);
        const double d = (d_ee < d_el) ? d_ee : d_el;
        if (d < min_dist) min_dist = d;
    }

    printf("  [CBF] min_dist=%.4f m (r_safe=%.2f m), shield_ticks=%d\n",
           min_dist, CBF_R_SAFE, shield_ticks);
    CHECK(shield_ticks > 0 && min_dist >= CBF_R_SAFE,
          "ECBF shield activates and strictly preserves ISO/TS 15066 separation radius (>= 0.22 m)");
}

static void test_fsm_fault_and_hysteresis(void) {
    simplex_fsm_t fsm;
    simplex_fsm_init(&fsm);

    simplex_input_t in = {
        .q               = { FB_HOME_Q1, FB_HOME_Q2 },
        .qd              = { 0.0, 0.0 },
        .human_pos       = { 2.0, 2.0 },
        .tau_ai          = { 0.0, 0.0 },
        .proposal_age_ms = 1.0,
        .ai_connected    = true,
        .plant_estop     = false
    };
    simplex_output_t out;

    /* Starts in FALLBACK; must hold for 200 consecutive clean ticks before re-entry */
    for (int i = 0; i < 199; ++i) {
        simplex_fsm_step(&fsm, &in, &out);
    }
    CHECK(out.state == STATE_FALLBACK,
          "FSM holds FALLBACK prior to 200 ms hysteresis completion");

    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_AI_NOMINAL,
          "FSM transitions to AI_NOMINAL after 200 consecutive clean ticks");

    /* Inject NaN torque -> immediate single-tick fallback */
    in.tau_ai[0] = NAN;
    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_FALLBACK && (out.fault_mask & FAULT_AI_NAN_INF),
          "FSM rejects NaN torque in 1 tick and switches to FALLBACK");

    /* Inject stale proposal (> SIMPLEX_STALE_LIMIT_MS) */
    in.tau_ai[0] = 0.0;
    in.proposal_age_ms = SIMPLEX_STALE_LIMIT_MS + 1.0;
    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_FALLBACK && (out.fault_mask & FAULT_AI_STALE),
          "FSM detects stale proposal > SIMPLEX_STALE_LIMIT_MS");

    /* Inject out-of-bounds torque spike (> 1.05 * tau_max) */
    in.proposal_age_ms = 1.0;
    in.tau_ai[0] = 100.0;
    in.tau_ai[1] = -50.0;
    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_FALLBACK && (out.fault_mask & FAULT_AI_TORQUE_BOUNDS) &&
          fabs(out.tau_out[0]) <= COBOT_TAU1_MAX + 1e-9 &&
          fabs(out.tau_out[1]) <= COBOT_TAU2_MAX + 1e-9,
          "FSM rejects out-of-bounds torque spike and clamps fallback output");

    /* Inject inner breach (< r_crit = 0.16 m) */
    in.tau_ai[0] = 0.0;
    in.tau_ai[1] = 0.0;
    double ee[2];
    cobot_fk_ee(in.q, ee);
    in.human_pos[0] = ee[0] + 0.10;
    in.human_pos[1] = ee[1];
    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_FALLBACK && (out.fault_mask & FAULT_INNER_BREACH),
          "FSM triggers FALLBACK on inner critical breach (< 0.16 m)");

    /* Inject joint limit violation */
    in.human_pos[0] = 2.0;
    in.human_pos[1] = 2.0;
    in.q[0] = 3.5;
    simplex_fsm_step(&fsm, &in, &out);
    CHECK(out.state == STATE_FALLBACK && (out.fault_mask & FAULT_JOINT_LIMIT),
          "FSM triggers FALLBACK on joint limit violation");

    /* Inject plant hardware E-STOP and verify latching */
    in.q[0] = FB_HOME_Q1;
    in.plant_estop = true;
    simplex_fsm_step(&fsm, &in, &out);
    in.plant_estop = false;
    simplex_output_t out_latched;
    simplex_fsm_step(&fsm, &in, &out_latched);
    CHECK(out.state == STATE_ESTOP && (out.fault_mask & FAULT_PLANT_ESTOP) &&
          out_latched.state == STATE_ESTOP &&
          isfinite(out.tau_out[0]) && isfinite(out.tau_out[1]),
          "FSM transitions immediately to STATE_ESTOP and latches until reset");
}

static int measure_settling_ticks(bool use_nn) {
    double q[2]  = { -0.8, -0.6 };
    double qd[2] = {  0.0,  0.0 };
    const double target[2] = { 0.5, 0.6 };
    const double human[2]  = { 2.0, 2.0 };

    nn_policy_t pol;
    nn_policy_init_default(&pol);

    int settled_streak = 0;
    for (int t = 0; t < 4000; ++t) {
        double u[2];
        if (use_nn) {
            nn_policy_infer(&pol, q, qd, target, human, u);
        } else {
            fallback_track_waypoint(q, qd, target, u);
        }
        cobot_rk4_step(q, qd, u, COBOT_DT);

        if (hypot(q[0] - target[0], q[1] - target[1]) < 0.05 &&
            hypot(qd[0], qd[1]) < 0.15) {
            settled_streak++;
            if (settled_streak >= 20) return t;
        } else {
            settled_streak = 0;
        }
    }
    return 4000;
}

static void test_nn_speedup_vs_fallback(void) {
    const int t_nn = measure_settling_ticks(true);
    const int t_fb = measure_settling_ticks(false);
    const double speedup = (double)t_fb / (double)(t_nn > 0 ? t_nn : 1);
    printf("  [PERF] NN settling=%d ms, Fallback settling=%d ms (speedup=%.2fx)\n",
           t_nn, t_fb, speedup);
    CHECK(speedup > 1.8, "Neural policy settles > 1.8x faster than fallback controller");
}

int main(void) {
    printf("=== SimplexRT Core C11 Unit Tests ===\n");
    test_kinematics_and_rk4();
    test_fallback_convergence();
    test_cbf_safety_invariant();
    test_fsm_fault_and_hysteresis();
    test_nn_speedup_vs_fallback();

    if (g_failures == 0) {
        printf("=== ALL CORE TESTS PASSED ===\n");
        return 0;
    }
    fprintf(stderr, "=== %d TEST(S) FAILED ===\n", g_failures);
    return 1;
}
