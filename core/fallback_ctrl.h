#ifndef SIMPLEXRT_FALLBACK_CTRL_H
#define SIMPLEXRT_FALLBACK_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Verified PD + Gravity-Compensation gains (Section 5.4) */
#define FB_KP1  35.0
#define FB_KP2  20.0
#define FB_KD1  12.0
#define FB_KD2  7.0

/* Default retracted safe home pose */
#define FB_HOME_Q1  (-1.5707963267948966)  /* -pi/2 */
#define FB_HOME_Q2  ( 0.0)

/* Compute provably stable PD + Gravity-Compensation safe-retract torque */
void fallback_compute_torque(const double q[2], const double qd[2],
                             const double human_pos[2], double u_out[2]);

/* Compute conservative PD + Gravity tracking torque toward a specific waypoint */
void fallback_track_waypoint(const double q[2], const double qd[2],
                             const double target_q[2], double u_out[2]);

/* Compute maximum viscous braking torque for E-STOP / hardware watchdog */
void fallback_estop_torque(const double q[2], const double qd[2], double u_out[2]);

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_FALLBACK_CTRL_H */
