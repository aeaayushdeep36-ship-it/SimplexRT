#include "kinematics.h"
#include <math.h>

/* Lumped inertial parameters */
static const double THETA1 = COBOT_I1 + COBOT_I2
                           + COBOT_M1 * COBOT_LC1 * COBOT_LC1
                           + COBOT_M2 * (COBOT_L1 * COBOT_L1 + COBOT_LC2 * COBOT_LC2);
static const double THETA2 = COBOT_M2 * COBOT_L1 * COBOT_LC2;
static const double THETA3 = COBOT_I2 + COBOT_M2 * COBOT_LC2 * COBOT_LC2;

void cobot_clamp_torque(const double u_in[2], double u_out[2]) {
    u_out[0] = cobot_clamp(u_in[0], -COBOT_TAU1_MAX, COBOT_TAU1_MAX);
    u_out[1] = cobot_clamp(u_in[1], -COBOT_TAU2_MAX, COBOT_TAU2_MAX);
}

void cobot_fk_ee(const double q[2], double ee[2]) {
    const double q12 = q[0] + q[1];
    ee[0] = COBOT_L1 * cos(q[0]) + COBOT_L2 * cos(q12);
    ee[1] = COBOT_L1 * sin(q[0]) + COBOT_L2 * sin(q12);
}

void cobot_fk_elbow(const double q[2], double elbow[2]) {
    elbow[0] = COBOT_L1 * cos(q[0]);
    elbow[1] = COBOT_L1 * sin(q[0]);
}

void cobot_jacobian_ee(const double q[2], double J[2][2]) {
    const double s1  = sin(q[0]);
    const double c1  = cos(q[0]);
    const double s12 = sin(q[0] + q[1]);
    const double c12 = cos(q[0] + q[1]);

    J[0][0] = -COBOT_L1 * s1 - COBOT_L2 * s12;
    J[0][1] = -COBOT_L2 * s12;
    J[1][0] =  COBOT_L1 * c1 + COBOT_L2 * c12;
    J[1][1] =  COBOT_L2 * c12;
}

void cobot_jacobian_dot_ee(const double q[2], const double qd[2], double Jdot[2][2]) {
    const double s1   = sin(q[0]);
    const double c1   = cos(q[0]);
    const double s12  = sin(q[0] + q[1]);
    const double c12  = cos(q[0] + q[1]);
    const double qd12 = qd[0] + qd[1];

    Jdot[0][0] = -COBOT_L1 * c1 * qd[0] - COBOT_L2 * c12 * qd12;
    Jdot[0][1] = -COBOT_L2 * c12 * qd12;
    Jdot[1][0] = -COBOT_L1 * s1 * qd[0] - COBOT_L2 * s12 * qd12;
    Jdot[1][1] = -COBOT_L2 * s12 * qd12;
}

void cobot_jacobian_elbow(const double q[2], double J_el[2][2]) {
    J_el[0][0] = -COBOT_L1 * sin(q[0]);
    J_el[0][1] =  0.0;
    J_el[1][0] =  COBOT_L1 * cos(q[0]);
    J_el[1][1] =  0.0;
}

void cobot_jacobian_dot_elbow(const double q[2], const double qd[2], double Jdot_el[2][2]) {
    Jdot_el[0][0] = -COBOT_L1 * cos(q[0]) * qd[0];
    Jdot_el[0][1] =  0.0;
    Jdot_el[1][0] = -COBOT_L1 * sin(q[0]) * qd[0];
    Jdot_el[1][1] =  0.0;
}

void cobot_inertia_matrix(const double q[2], double M[2][2]) {
    const double c2 = cos(q[1]);
    M[0][0] = THETA1 + 2.0 * THETA2 * c2;
    M[0][1] = THETA3 + THETA2 * c2;
    M[1][0] = M[0][1];
    M[1][1] = THETA3;
}

bool cobot_inertia_inverse(const double q[2], double Minv[2][2]) {
    double M[2][2];
    cobot_inertia_matrix(q, M);
    const double det = M[0][0] * M[1][1] - M[0][1] * M[1][0];
    if (det <= 1e-12) {
        Minv[0][0] = Minv[0][1] = Minv[1][0] = Minv[1][1] = 0.0;
        return false;
    }
    const double inv_det = 1.0 / det;
    Minv[0][0] =  M[1][1] * inv_det;
    Minv[0][1] = -M[0][1] * inv_det;
    Minv[1][0] = -M[1][0] * inv_det;
    Minv[1][1] =  M[0][0] * inv_det;
    return true;
}

void cobot_coriolis_vec(const double q[2], const double qd[2], double hC[2]) {
    const double s2 = sin(q[1]);
    hC[0] = -THETA2 * s2 * (2.0 * qd[0] * qd[1] + qd[1] * qd[1]);
    hC[1] =  THETA2 * s2 * (qd[0] * qd[0]);
}

void cobot_gravity_vec(const double q[2], double G[2]) {
    const double c1  = cos(q[0]);
    const double c12 = cos(q[0] + q[1]);
    G[0] = (COBOT_M1 * COBOT_LC1 + COBOT_M2 * COBOT_L1) * COBOT_GRAV * c1
         + COBOT_M2 * COBOT_LC2 * COBOT_GRAV * c12;
    G[1] = COBOT_M2 * COBOT_LC2 * COBOT_GRAV * c12;
}

void cobot_forward_accel(const double q[2], const double qd[2],
                         const double u[2], double qdd[2]) {
    double Minv[2][2];
    double hC[2], G[2];
    if (!cobot_inertia_inverse(q, Minv)) {
        qdd[0] = 0.0;
        qdd[1] = 0.0;
        return;
    }
    cobot_coriolis_vec(q, qd, hC);
    cobot_gravity_vec(q, G);

    const double rhs0 = u[0] - hC[0] - G[0] - COBOT_B1 * qd[0];
    const double rhs1 = u[1] - hC[1] - G[1] - COBOT_B2 * qd[1];

    qdd[0] = Minv[0][0] * rhs0 + Minv[0][1] * rhs1;
    qdd[1] = Minv[1][0] * rhs0 + Minv[1][1] * rhs1;
}

static void state_deriv(const double x[4], const double u[2], double dx[4]) {
    const double q[2]  = { x[0], x[1] };
    const double qd[2] = { x[2], x[3] };
    double qdd[2];
    cobot_forward_accel(q, qd, u, qdd);
    dx[0] = qd[0];
    dx[1] = qd[1];
    dx[2] = qdd[0];
    dx[3] = qdd[1];
}

void cobot_rk4_step(double q[2], double qd[2], const double u[2], double dt) {
    double u_clamped[2];
    cobot_clamp_torque(u, u_clamped);

    const double x0[4] = { q[0], q[1], qd[0], qd[1] };
    double k1[4], k2[4], k3[4], k4[4], xt[4];

    state_deriv(x0, u_clamped, k1);

    for (int i = 0; i < 4; ++i) xt[i] = x0[i] + 0.5 * dt * k1[i];
    state_deriv(xt, u_clamped, k2);

    for (int i = 0; i < 4; ++i) xt[i] = x0[i] + 0.5 * dt * k2[i];
    state_deriv(xt, u_clamped, k3);

    for (int i = 0; i < 4; ++i) xt[i] = x0[i] + dt * k3[i];
    state_deriv(xt, u_clamped, k4);

    q[0]  = x0[0] + (dt / 6.0) * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]);
    q[1]  = x0[1] + (dt / 6.0) * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]);
    qd[0] = x0[2] + (dt / 6.0) * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]);
    qd[1] = x0[3] + (dt / 6.0) * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]);

    /* Joint limit hard stops (inelastic damping on impact) */
    if (q[0] < COBOT_Q1_MIN) {
        q[0] = COBOT_Q1_MIN;
        if (qd[0] < 0.0) qd[0] = -0.1 * qd[0];
    } else if (q[0] > COBOT_Q1_MAX) {
        q[0] = COBOT_Q1_MAX;
        if (qd[0] > 0.0) qd[0] = -0.1 * qd[0];
    }

    if (q[1] < COBOT_Q2_MIN) {
        q[1] = COBOT_Q2_MIN;
        if (qd[1] < 0.0) qd[1] = -0.1 * qd[1];
    } else if (q[1] > COBOT_Q2_MAX) {
        q[1] = COBOT_Q2_MAX;
        if (qd[1] > 0.0) qd[1] = -0.1 * qd[1];
    }

    qd[0] = cobot_clamp(qd[0], -COBOT_QD1_MAX, COBOT_QD1_MAX);
    qd[1] = cobot_clamp(qd[1], -COBOT_QD2_MAX, COBOT_QD2_MAX);
}

double cobot_total_energy(const double q[2], const double qd[2]) {
    double M[2][2];
    cobot_inertia_matrix(q, M);
    const double ke = 0.5 * (M[0][0] * qd[0] * qd[0]
                           + 2.0 * M[0][1] * qd[0] * qd[1]
                           + M[1][1] * qd[1] * qd[1]);
    const double y1 = COBOT_LC1 * sin(q[0]);
    const double y2 = COBOT_L1 * sin(q[0]) + COBOT_LC2 * sin(q[0] + q[1]);
    const double pe = COBOT_M1 * COBOT_GRAV * y1 + COBOT_M2 * COBOT_GRAV * y2;
    return ke + pe;
}
