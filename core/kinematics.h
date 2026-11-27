#ifndef SIMPLEXRT_KINEMATICS_H
#define SIMPLEXRT_KINEMATICS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COBOT_PI        3.14159265358979323846

/* 2-DOF Planar Cobot Physical Parameters (Section 5.1) */
#define COBOT_L1        0.50
#define COBOT_L2        0.40
#define COBOT_LC1       0.25
#define COBOT_LC2       0.20
#define COBOT_M1        2.0
#define COBOT_M2        1.5
#define COBOT_I1        ((1.0 / 12.0) * COBOT_M1 * COBOT_L1 * COBOT_L1)
#define COBOT_I2        ((1.0 / 12.0) * COBOT_M2 * COBOT_L2 * COBOT_L2)
#define COBOT_GRAV      9.81
#define COBOT_B1        0.15
#define COBOT_B2        0.10

#define COBOT_TAU1_MAX  40.0
#define COBOT_TAU2_MAX  25.0

#define COBOT_Q1_MIN    (-COBOT_PI)
#define COBOT_Q1_MAX    ( COBOT_PI)
#define COBOT_Q2_MIN    (-2.6)
#define COBOT_Q2_MAX    ( 2.6)

#define COBOT_QD1_MAX   6.0
#define COBOT_QD2_MAX   8.0

#define COBOT_DT        0.001

/* Clamp helper */
static inline double cobot_clamp(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Clamp torque vector to actuator limits */
void cobot_clamp_torque(const double u_in[2], double u_out[2]);

/* Forward kinematics: end-effector [x, y] and elbow [x, y] */
void cobot_fk_ee(const double q[2], double ee[2]);
void cobot_fk_elbow(const double q[2], double elbow[2]);

/* End-effector Jacobian J(q) and time derivative Jdot(q, qd) */
void cobot_jacobian_ee(const double q[2], double J[2][2]);
void cobot_jacobian_dot_ee(const double q[2], const double qd[2], double Jdot[2][2]);

/* Elbow Jacobian J_el(q) and time derivative Jdot_el(q, qd) */
void cobot_jacobian_elbow(const double q[2], double J_el[2][2]);
void cobot_jacobian_dot_elbow(const double q[2], const double qd[2], double Jdot_el[2][2]);

/* Euler-Lagrange dynamics components */
void cobot_inertia_matrix(const double q[2], double M[2][2]);
bool cobot_inertia_inverse(const double q[2], double Minv[2][2]);
void cobot_coriolis_vec(const double q[2], const double qd[2], double hC[2]);
void cobot_gravity_vec(const double q[2], double G[2]);

/* Forward acceleration: qdd = M(q)^-1 (u - hC - G - B*qd) */
void cobot_forward_accel(const double q[2], const double qd[2],
                         const double u[2], double qdd[2]);

/* 4th-order Runge-Kutta integration step with joint-limit hard stops */
void cobot_rk4_step(double q[2], double qd[2], const double u[2], double dt);

/* Total mechanical energy (kinetic + potential) for conservation tests */
double cobot_total_energy(const double q[2], const double qd[2]);

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_KINEMATICS_H */
