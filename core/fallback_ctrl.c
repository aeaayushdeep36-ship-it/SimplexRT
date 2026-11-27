#include "fallback_ctrl.h"
#include "cbf_filter.h"
#include "kinematics.h"
#include <math.h>

static void select_safe_retract_pose(const double human_pos[2], double q_safe[2]) {
    /* Candidate 1: default downward retracted home (-pi/2, 0) */
    const double cand1[2] = { FB_HOME_Q1, FB_HOME_Q2 };
    double d_ee = 0.0, d_el = 0.0;
    cbf_compute_barrier(cand1, human_pos, &d_ee, &d_el);
    if (d_ee > CBF_R_WARN && d_el > CBF_R_WARN) {
        q_safe[0] = cand1[0];
        q_safe[1] = cand1[1];
        return;
    }

    /* Candidate 2: folded upward pose away from lower workspace */
    const double cand2[2] = {  COBOT_PI / 2.0,  0.0 };
    cbf_compute_barrier(cand2, human_pos, &d_ee, &d_el);
    if (d_ee > CBF_R_WARN && d_el > CBF_R_WARN) {
        q_safe[0] = cand2[0];
        q_safe[1] = cand2[1];
        return;
    }

    /* Candidate 3: folded left/right away from human_pos[0] */
    q_safe[0] = (human_pos[0] >= 0.0) ? COBOT_PI : 0.0;
    q_safe[1] = (human_pos[0] >= 0.0) ? -1.8 : 1.8;
}

void fallback_compute_torque(const double q[2], const double qd[2],
                             const double human_pos[2], double u_out[2]) {
    double q_safe[2];
    select_safe_retract_pose(human_pos, q_safe);
    fallback_track_waypoint(q, qd, q_safe, u_out);
}

void fallback_track_waypoint(const double q[2], const double qd[2],
                             const double target_q[2], double u_out[2]) {
    double G[2];
    cobot_gravity_vec(q, G);

    double u[2];
    u[0] = G[0] + FB_KP1 * (target_q[0] - q[0]) - FB_KD1 * qd[0];
    u[1] = G[1] + FB_KP2 * (target_q[1] - q[1]) - FB_KD2 * qd[1];
    cobot_clamp_torque(u, u_out);
}

void fallback_estop_torque(const double q[2], const double qd[2], double u_out[2]) {
    double G[2];
    cobot_gravity_vec(q, G);

    double u[2];
    u[0] = -15.0 * qd[0] + G[0];
    u[1] = -15.0 * qd[1] + G[1];
    cobot_clamp_torque(u, u_out);
}
