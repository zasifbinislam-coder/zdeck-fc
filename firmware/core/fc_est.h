#ifndef FC_EST_H
#define FC_EST_H

#include "fc_att.h"

/* Mahony complementary attitude filter (gyro + accel [+ mag yaw]).
 * Frames: body FRD, world NED. accel in m/s^2 (specific force), gyro rad/s, mag any unit. */
typedef struct {
    fc_quat q;
    fc_vec3 bias;          /* estimated gyro bias, rad/s */
    float   kp, ki;        /* accel P / I gains */
    float   kp_mag;        /* yaw correction gain */
    float   g;             /* local gravity, m/s^2 */
    float   accel_gate;    /* accept accel if | |a|-g | < gate*g (rejects manoeuvre/vibration) */
    int     accel_ok;      /* diagnostic: last accel sample used? */
} fc_mahony;

void fc_mahony_init(fc_mahony *m, float kp, float ki, float kp_mag);
/* mag may be NULL. Call at fixed rate. */
void fc_mahony_update(fc_mahony *m, fc_vec3 gyro, fc_vec3 accel, const fc_vec3 *mag, float dt);
/* Initialise attitude from a static accel (+mag) sample. */
void fc_mahony_align(fc_mahony *m, fc_vec3 accel, const fc_vec3 *mag);

/* Tilt-compensated magnetic heading, rad. */
float fc_mag_heading(float roll, float pitch, fc_vec3 mag);

/* Pre-arm gyro calibration: feed samples while the vehicle sits still, then finish.
 * finish returns 0 (and leaves *bias alone) if there were too few samples or the
 * vehicle moved (any axis spread > max_spread rad/s). */
typedef struct { fc_vec3 sum, lo, hi; int n; } fc_gyrocal;
void fc_gyrocal_start(fc_gyrocal *c);
void fc_gyrocal_add(fc_gyrocal *c, fc_vec3 gyro);
int  fc_gyrocal_finish(const fc_gyrocal *c, float max_spread, fc_vec3 *bias);

/* Compass-motor calibration: least-squares slope of each mag axis against one input
 * (throttle, or pump command), measured on the ground with the aircraft held down.
 * In flight: mag_corrected = mag - k_thr * throttle - k_pump * pump. */
typedef struct { double n, sx, sxx, sy[3], sxy[3]; } fc_linfit3;
void fc_linfit3_start(fc_linfit3 *f);
void fc_linfit3_add(fc_linfit3 *f, float x, fc_vec3 y);
/* 0 if the input did not vary enough to fit a slope */
int  fc_linfit3_slope(const fc_linfit3 *f, fc_vec3 *k);

#endif
