#ifndef FC_IMU_H
#define FC_IMU_H

#include "fc_filter.h"
#include "fc_core.h"

/* IMU front end. Runs at the sensor rate (e.g. 2 kHz, well above the 400 Hz control loop) so
 * vibration is removed BEFORE the loop samples it; sampling raw data at loop rate folds rotor
 * vibration (and its harmonics) down to low frequencies where no filter can remove it.
 *   gyro : low-pass, then a notch at each motor's rotor frequency and at twice it
 *          (blade pass of a 2-blade prop), centred on ESC RPM telemetry every loop
 *   accel: low-pass, then averaged over the loop period */
#define FC_IMU_HARMONICS 2

typedef struct {
    float fs;                          /* sensor sample rate, Hz */
    float notch_q, notch_min_hz;
    int   notch_on, motors;
    fc_biquad g_lpf[3], a_lpf[3];
    fc_biquad notch[FC_MAX_MOTORS][FC_IMU_HARMONICS][3];
    fc_vec3 gyro;                      /* latest filtered gyro */
    fc_vec3 acc_sum;
    int     acc_n;
    /* clipping: a sample at the edge of the accelerometer range is wrong by an unknown amount */
    float   accel_range;               /* m/s^2, 0 = unknown */
    int     clip_n;
    float   clip_ratio;                /* clipped fraction of the samples in the last read */
    unsigned clip_total;
} fc_imu;

void fc_imu_init(fc_imu *m, float fs, float gyro_lpf_hz, float accel_lpf_hz, int notch_on);
void fc_imu_set_accel_range(fc_imu *m, float range);   /* e.g. 16 g = 156.9 m/s^2 */
/* Rotor frequencies in Hz (bidirectional DShot / ESC telemetry). Call once per loop. */
void fc_imu_set_rpm(fc_imu *m, const float hz[], int n);
void fc_imu_push(fc_imu *m, fc_vec3 gyro, fc_vec3 accel);
/* Filtered gyro, and the accel average since the previous read. Returns the number of samples;
 * 0 means accel is not a measurement and must not be used. */
int fc_imu_read(fc_imu *m, fc_vec3 *gyro, fc_vec3 *accel);

#endif
