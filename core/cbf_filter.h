#ifndef SIMPLEXRT_CBF_FILTER_H
#define SIMPLEXRT_CBF_FILTER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ISO/TS 15066 Separation Radii (meters) */
#define CBF_R_SAFE          0.22
#define CBF_R_WARN          0.35
#define CBF_R_CRIT          0.16

/* Critically damped 2nd-order ECBF gains (lambda1 = lambda2 = 12.0) */
#define CBF_K1              24.0
#define CBF_K0              144.0
#define CBF_EPS_SING        1e-5
#define CBF_VERIFY_TOL      1e-6

/* ISO/TS 15066 near-boundary end-effector speed cap (m/s) */
#define CBF_WARN_SPEED_MAX  0.25

typedef struct {
    double tau_safe[2];
    double barrier_h;       /* min(h_ee, h_elbow) in m^2 */
    double dist_ee;         /* ||p_ee - p_h|| in m */
    double dist_elbow;      /* ||p_elbow - p_h|| in m */
    bool   shield_active;   /* true if torque was modified by ECBF or speed scaling */
    bool   infeasible;      /* true if actuator saturation or singularity prevents safety */
} cbf_result_t;

/* Compute minimum barrier h(q) = min(h_ee, h_elbow) and distances */
double cbf_compute_barrier(const double q[2], const double human_pos[2],
                           double *dist_ee_out, double *dist_elbow_out);

/* Apply 2nd-order ECBF minimum-norm torque projection + ISO/TS 15066 speed scaling */
void cbf_filter_apply(const double q[2], const double qd[2],
                      const double human_pos[2], const double tau_ai[2],
                      cbf_result_t *res);

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_CBF_FILTER_H */
