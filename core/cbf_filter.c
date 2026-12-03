#include "cbf_filter.h"
#include "kinematics.h"
#include <math.h>

typedef struct {
    double h;
    double hdot;
    double a[2];
    double psi_req;
    double dist;
} barrier_constraint_t;

static void build_point_constraint(const double p[2], const double human_pos[2],
                                   const double J[2][2], const double Jdot[2][2],
                                   const double qd[2], const double Minv[2][2],
                                   const double drift[2], barrier_constraint_t *c) {
    const double dp[2] = { p[0] - human_pos[0], p[1] - human_pos[1] };
    const double d2    = dp[0] * dp[0] + dp[1] * dp[1];
    c->dist = sqrt(d2);
    c->h    = d2 - CBF_R_SAFE * CBF_R_SAFE;

    /* Point velocity v = J * qd */
    const double v[2] = {
        J[0][0] * qd[0] + J[0][1] * qd[1],
        J[1][0] * qd[0] + J[1][1] * qd[1]
    };
    c->hdot = 2.0 * (dp[0] * v[0] + dp[1] * v[1]);

    /* J * Minv */
    double JM[2][2];
    JM[0][0] = J[0][0] * Minv[0][0] + J[0][1] * Minv[1][0];
    JM[0][1] = J[0][0] * Minv[0][1] + J[0][1] * Minv[1][1];
    JM[1][0] = J[1][0] * Minv[0][0] + J[1][1] * Minv[1][0];
    JM[1][1] = J[1][0] * Minv[0][1] + J[1][1] * Minv[1][1];

    /* a^T = 2 * dp^T * (J * Minv) */
    c->a[0] = 2.0 * (dp[0] * JM[0][0] + dp[1] * JM[1][0]);
    c->a[1] = 2.0 * (dp[0] * JM[0][1] + dp[1] * JM[1][1]);

    /* Jdot * qd - J * Minv * drift */
    const double jdot_qd[2] = {
        Jdot[0][0] * qd[0] + Jdot[0][1] * qd[1],
        Jdot[1][0] * qd[0] + Jdot[1][1] * qd[1]
    };
    const double jm_drift[2] = {
        JM[0][0] * drift[0] + JM[0][1] * drift[1],
        JM[1][0] * drift[0] + JM[1][1] * drift[1]
    };
    const double acc_drift[2] = {
        jdot_qd[0] - jm_drift[0],
        jdot_qd[1] - jm_drift[1]
    };

    const double v_norm2 = v[0] * v[0] + v[1] * v[1];
    const double b = 2.0 * v_norm2 + 2.0 * (dp[0] * acc_drift[0] + dp[1] * acc_drift[1]);

    c->psi_req = -b - CBF_K1 * c->hdot - CBF_K0 * c->h;
}

static bool project_halfspace(const barrier_constraint_t *c, double u[2], bool *modified) {
    const double lhs = c->a[0] * u[0] + c->a[1] * u[1];
    if (lhs >= c->psi_req) {
        return true;
    }

    const double a_norm2 = c->a[0] * c->a[0] + c->a[1] * c->a[1];
    if (a_norm2 <= CBF_EPS_SING) {
        return false;
    }

    const double alpha = (c->psi_req - lhs) / a_norm2;
    u[0] += alpha * c->a[0];
    u[1] += alpha * c->a[1];
    *modified = true;

    cobot_clamp_torque(u, u);

    const double lhs_post = c->a[0] * u[0] + c->a[1] * u[1];
    return (lhs_post >= c->psi_req - CBF_VERIFY_TOL);
}

double cbf_compute_barrier(const double q[2], const double human_pos[2],
                           double *dist_ee_out, double *dist_elbow_out) {
    double ee[2], elbow[2];
    cobot_fk_ee(q, ee);
    cobot_fk_elbow(q, elbow);

    const double dx_ee = ee[0] - human_pos[0];
    const double dy_ee = ee[1] - human_pos[1];
    const double d2_ee = dx_ee * dx_ee + dy_ee * dy_ee;

    const double dx_el = elbow[0] - human_pos[0];
    const double dy_el = elbow[1] - human_pos[1];
    const double d2_el = dx_el * dx_el + dy_el * dy_el;

    if (dist_ee_out)    *dist_ee_out    = sqrt(d2_ee);
    if (dist_elbow_out) *dist_elbow_out = sqrt(d2_el);

    const double h_ee = d2_ee - CBF_R_SAFE * CBF_R_SAFE;
    const double h_el = d2_el - CBF_R_SAFE * CBF_R_SAFE;
    return (h_ee < h_el) ? h_ee : h_el;
}

void cbf_filter_apply(const double q[2], const double qd[2],
                      const double human_pos[2], const double tau_ai[2],
                      cbf_result_t *res) {
    double ee[2], elbow[2];
    double J_ee[2][2], Jdot_ee[2][2];
    double J_el[2][2], Jdot_el[2][2];
    double Minv[2][2], hC[2], G[2];

    cobot_fk_ee(q, ee);
    cobot_fk_elbow(q, elbow);
    cobot_jacobian_ee(q, J_ee);
    cobot_jacobian_dot_ee(q, qd, Jdot_ee);
    cobot_jacobian_elbow(q, J_el);
    cobot_jacobian_dot_elbow(q, qd, Jdot_el);

    res->shield_active = false;
    res->infeasible    = false;

    if (!isfinite(q[0]) || !isfinite(q[1]) || !isfinite(qd[0]) || !isfinite(qd[1]) ||
        !isfinite(human_pos[0]) || !isfinite(human_pos[1]) ||
        !isfinite(tau_ai[0]) || !isfinite(tau_ai[1])) {
        res->tau_safe[0] = 0.0;
        res->tau_safe[1] = 0.0;
        res->barrier_h   = -1.0;
        res->dist_ee     = 0.0;
        res->dist_elbow  = 0.0;
        res->infeasible  = true;
        return;
    }

    if (!cobot_inertia_inverse(q, Minv)) {
        res->tau_safe[0] = 0.0;
        res->tau_safe[1] = 0.0;
        res->barrier_h   = -1.0;
        res->dist_ee     = 0.0;
        res->dist_elbow  = 0.0;
        res->infeasible  = true;
        return;
    }

    cobot_coriolis_vec(q, qd, hC);
    cobot_gravity_vec(q, G);
    const double drift[2] = {
        hC[0] + G[0] + COBOT_B1 * qd[0],
        hC[1] + G[1] + COBOT_B2 * qd[1]
    };

    barrier_constraint_t c_ee, c_el;
    build_point_constraint(ee, human_pos, J_ee, Jdot_ee, qd, Minv, drift, &c_ee);
    build_point_constraint(elbow, human_pos, J_el, Jdot_el, qd, Minv, drift, &c_el);

    res->dist_ee    = c_ee.dist;
    res->dist_elbow = c_el.dist;
    res->barrier_h  = (c_ee.h < c_el.h) ? c_ee.h : c_el.h;

    double u[2];
    cobot_clamp_torque(tau_ai, u);
    if (fabs(u[0] - tau_ai[0]) > 1e-12 || fabs(u[1] - tau_ai[1]) > 1e-12) {
        res->shield_active = true;
    }

    /* ISO/TS 15066 Speed Scaling inside warning annulus (r_safe < dist < r_warn) */
    if (c_ee.dist > CBF_R_SAFE && c_ee.dist < CBF_R_WARN) {
        const double v_ee[2] = {
            J_ee[0][0] * qd[0] + J_ee[0][1] * qd[1],
            J_ee[1][0] * qd[0] + J_ee[1][1] * qd[1]
        };
        const double speed = sqrt(v_ee[0] * v_ee[0] + v_ee[1] * v_ee[1]);
        if (speed > CBF_WARN_SPEED_MAX) {
            const double depth = (CBF_R_WARN - c_ee.dist) / (CBF_R_WARN - CBF_R_SAFE);
            const double damp_gain = 18.0 * depth * (speed - CBF_WARN_SPEED_MAX) / speed;
            /* Cartesian damping force mapped to joint torque via J^T */
            const double fx = -damp_gain * v_ee[0];
            const double fy = -damp_gain * v_ee[1];
            u[0] += J_ee[0][0] * fx + J_ee[1][0] * fy;
            u[1] += J_ee[0][1] * fx + J_ee[1][1] * fy;
            cobot_clamp_torque(u, u);
            res->shield_active = true;
        }
    }

    /* Enforce both end-effector and elbow ECBF constraints (most critical first) */
    bool ok = true;
    const barrier_constraint_t *first  = (c_ee.h <= c_el.h) ? &c_ee : &c_el;
    const barrier_constraint_t *second = (c_ee.h <= c_el.h) ? &c_el : &c_ee;

    if (!project_halfspace(first, u, &res->shield_active)) {
        ok = false;
    }
    if (ok && !project_halfspace(second, u, &res->shield_active)) {
        ok = false;
    }
    /* Re-verify both constraints against CBF_VERIFY_TOL after projection + clamping */
    if (ok) {
        const double lhs1 = first->a[0] * u[0] + first->a[1] * u[1];
        if (lhs1 < first->psi_req - CBF_VERIFY_TOL) {
            if (!project_halfspace(first, u, &res->shield_active)) {
                ok = false;
            }
        }
        if (ok) {
            const double lhs1_final = first->a[0] * u[0] + first->a[1] * u[1];
            const double lhs2_final = second->a[0] * u[0] + second->a[1] * u[1];
            if (lhs1_final < first->psi_req - CBF_VERIFY_TOL ||
                lhs2_final < second->psi_req - CBF_VERIFY_TOL) {
                ok = false;
            }
        }
    }

    res->tau_safe[0] = u[0];
    res->tau_safe[1] = u[1];
    res->infeasible  = !ok;
}
