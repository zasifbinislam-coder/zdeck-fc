#ifndef FC_EKF_H
#define FC_EKF_H

#include "fc_att.h"

/* 15-state error-state EKF: attitude, velocity, position, gyro bias, accel bias.
 * World NED, body FRD. IMU drives the prediction; GNSS, baro and heading correct it.
 * Every measurement is innovation-gated, so a bad sensor sample is rejected, not fused. */
#define FC_EKF_N 15

typedef struct {
    fc_quat q;                     /* body -> world */
    fc_vec3 vel, pos;              /* NED, m/s and m */
    fc_vec3 bg, ba;                /* gyro bias rad/s, accel bias m/s^2 */
    float   P[FC_EKF_N][FC_EKF_N]; /* error covariance: [att(3) vel(3) pos(3) bg(3) ba(3)] */

    float gyro_nd, accel_nd;       /* noise densities: rad/s/sqrt(Hz), m/s^2/sqrt(Hz) */
    float bg_rw, ba_rw;            /* bias random walks */
    float gate;                    /* innovation gate, in standard deviations */

    unsigned rejects_gnss, rejects_baro, rejects_yaw, resets_gnss;

    /* history of position/velocity, one entry per predict, for delayed measurements */
#define FC_EKF_HIST 128
    fc_vec3 hist_pos[FC_EKF_HIST], hist_vel[FC_EKF_HIST];
    int     hist_head, hist_count;
    float   dt_last;
    float   t_since_gnss;   /* s since a GNSS fix was last fused */
    float   t_since_baro;   /* s since a baro sample was last fused */
    unsigned resets_baro;
    int     yaw_aligned;    /* a first heading has been taken */
    float   vib_t;          /* s left in vibration mode (accelerometer distrusted) */
    float   vib_scale;      /* vertical accel noise multiplier in vibration mode */
    float   vib_scale_h;    /* horizontal accel noise multiplier in vibration mode */
} fc_ekf;

void fc_ekf_init(fc_ekf *e, fc_quat q0, fc_vec3 vel0, fc_vec3 pos0, fc_vec3 gyro_bias0);
void fc_ekf_predict(fc_ekf *e, fc_vec3 gyro, fc_vec3 accel, float dt);

/* Each returns 1 if fused, 0 if rejected by the gate.
 * GNSS: NED velocity + horizontal position; the fix is accepted or rejected as a whole. */
int fc_ekf_fuse_gnss(fc_ekf *e, fc_vec3 vel, float pos_n, float pos_e, float vel_sd, float pos_sd);
/* Same, for a fix that describes the aircraft `delay` seconds ago (receivers are 100-200 ms late).
 * The fix is compared with the stored state from that moment, not with the current one.
 * If fixes keep being rejected for 5 s, position and velocity are reset to GNSS. */
int fc_ekf_fuse_gnss_delayed(fc_ekf *e, fc_vec3 vel, float pos_n, float pos_e,
                             float vel_sd, float pos_sd, float delay);
/* Horizontal position can be trusted: a fix fused within the last second and variance small. */
int fc_ekf_pos_ok(const fc_ekf *e);
/* Rejected for 2 s in a row -> height is reset to baro (the IMU-propagated height is the
 * suspect then, e.g. after accelerometer clipping). */
int fc_ekf_fuse_baro(fc_ekf *e, float alt_up, float sd);
/* Tell the EKF how much of the last loop's accelerometer data was clipped. Any clipping puts
 * it in vibration mode for 2 s: accelerometer noise x vib_scale (vertical) / vib_scale_h
 * (horizontal), so baro and GNSS dominate. */
void fc_ekf_set_clipping(fc_ekf *e, float clip_ratio);
/* Heading from tilt-compensated mag or dual-antenna GNSS, rad. */
int fc_ekf_fuse_yaw(fc_ekf *e, float yaw, float sd);

#endif
