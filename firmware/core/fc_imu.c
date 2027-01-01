#include "fc_imu.h"
#include <string.h>
#include <math.h>

void fc_imu_init(fc_imu *m, float fs, float gyro_lpf_hz, float accel_lpf_hz, int notch_on)
{
    memset(m, 0, sizeof *m);
    m->fs = fs; m->notch_on = notch_on; m->notch_q = 3.0f; m->notch_min_hz = 25.0f;
    for (int a = 0; a < 3; a++) {
        fc_biquad_lpf(&m->g_lpf[a], fs, gyro_lpf_hz);
        fc_biquad_lpf(&m->a_lpf[a], fs, accel_lpf_hz);
    }
    for (int k = 0; k < FC_MAX_MOTORS; k++)
        for (int h = 0; h < FC_IMU_HARMONICS; h++)
            for (int a = 0; a < 3; a++) m->notch[k][h][a].bypass = 1;
}

void fc_imu_set_accel_range(fc_imu *m, float range) { m->accel_range = range; }

void fc_imu_set_rpm(fc_imu *m, const float hz[], int n)
{
    if (!m->notch_on) return;
    m->motors = n > FC_MAX_MOTORS ? FC_MAX_MOTORS : n;
    for (int k = 0; k < m->motors; k++)
        for (int h = 0; h < FC_IMU_HARMONICS; h++) {
            float f = hz[k] * (float)(h + 1);
            /* a stopped or very slow motor makes no vibration worth a notch's phase lag */
            if (f < m->notch_min_hz) f = 0.0f;
            for (int a = 0; a < 3; a++) {
                int was_bypassed = m->notch[k][h][a].bypass;
                fc_biquad_notch(&m->notch[k][h][a], m->fs, f, m->notch_q);
                if (was_bypassed && !m->notch[k][h][a].bypass) {
                    /* switching in: start from the current history so there is no jump */
                    fc_biquad *b = &m->notch[k][h][a];
                    b->y1 = b->x1; b->y2 = b->x2;
                }
            }
        }
}

void fc_imu_push(fc_imu *m, fc_vec3 g, fc_vec3 a)
{
    float gv[3] = {g.x, g.y, g.z}, av[3] = {a.x, a.y, a.z};
    if (m->accel_range > 0.0f) {
        float lim = 0.99f * m->accel_range;
        if (fabsf(a.x) >= lim || fabsf(a.y) >= lim || fabsf(a.z) >= lim) { m->clip_n++; m->clip_total++; }
    }
    for (int i = 0; i < 3; i++) {
        float x = fc_biquad_apply(&m->g_lpf[i], gv[i]);
        for (int k = 0; k < m->motors; k++)
            for (int h = 0; h < FC_IMU_HARMONICS; h++) x = fc_biquad_apply(&m->notch[k][h][i], x);
        gv[i] = x;
        av[i] = fc_biquad_apply(&m->a_lpf[i], av[i]);
    }
    m->gyro.x = gv[0]; m->gyro.y = gv[1]; m->gyro.z = gv[2];
    m->acc_sum.x += av[0]; m->acc_sum.y += av[1]; m->acc_sum.z += av[2];
    m->acc_n++;
}

int fc_imu_read(fc_imu *m, fc_vec3 *gyro, fc_vec3 *accel)
{
    const int n = m->acc_n;
    *gyro = m->gyro;
    accel->x = accel->y = accel->z = 0.0f;
    m->clip_ratio = 0.0f;
    if (m->acc_n > 0) {
        float k = 1.0f / (float)m->acc_n;
        accel->x = m->acc_sum.x * k; accel->y = m->acc_sum.y * k; accel->z = m->acc_sum.z * k;
        m->clip_ratio = (float)m->clip_n * k;
    }
    m->acc_sum.x = m->acc_sum.y = m->acc_sum.z = 0.0f;
    m->acc_n = 0; m->clip_n = 0;
    return n;
}
