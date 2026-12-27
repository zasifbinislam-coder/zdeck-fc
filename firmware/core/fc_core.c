#include "fc_core.h"
#include <math.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void fc_pid_init(fc_pid *p, float kp, float ki, float kd,
                 float i_limit, float out_limit, float d_lpf_alpha)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->i_limit = i_limit; p->out_limit = out_limit; p->d_lpf_alpha = d_lpf_alpha;
    fc_pid_reset(p);
}

void fc_pid_reset(fc_pid *p) { p->integ = 0; p->prev_meas = 0; p->d_filt = 0; p->init = 0; }

float fc_pid_update(fc_pid *p, float setpoint, float meas, float dt, int freeze_i)
{
    if (dt <= 0.0f) return 0.0f;
    float err = setpoint - meas;

    if (!p->init) { p->prev_meas = meas; p->init = 1; }
    float d_raw = -(meas - p->prev_meas) / dt;   /* derivative on measurement */
    p->prev_meas = meas;
    p->d_filt += p->d_lpf_alpha * (d_raw - p->d_filt);

    if (!freeze_i) p->integ = clampf(p->integ + p->ki * err * dt, -p->i_limit, p->i_limit);

    return clampf(p->kp * err + p->integ + p->kd * p->d_filt, -p->out_limit, p->out_limit);
}

void fc_mixer_quad_x(fc_mixer *m)
{
    /* order: FR(CCW), BL(CCW), FL(CW), BR(CW) — ArduPilot QUAD X convention */
    static const float r[4] = {-1,  1,  1, -1};
    static const float p[4] = { 1, -1,  1, -1};
    static const float y[4] = {-1, -1,  1,  1};
    m->n = 4;
    for (int i = 0; i < 4; i++) { m->roll[i] = r[i]; m->pitch[i] = p[i]; m->yaw[i] = y[i]; }
}

void fc_mixer_hexa_x(fc_mixer *m)
{
    static const float r[6] = {-0.5f, 0.5f, 0.5f, -0.5f, -1.0f, 1.0f};
    static const float p[6] = { 0.866f, -0.866f, 0.866f, -0.866f, 0.0f, 0.0f};
    static const float y[6] = {-1, 1, 1, -1, 1, -1};
    m->n = 6;
    for (int i = 0; i < 6; i++) { m->roll[i] = r[i]; m->pitch[i] = p[i]; m->yaw[i] = y[i]; }
}

int fc_mixer_run(const fc_mixer *m, float roll, float pitch, float yaw,
                 float thrust, float out[FC_MAX_MOTORS])
{
    float v[FC_MAX_MOTORS], lo = 1e9f, hi = -1e9f;
    for (int i = 0; i < m->n; i++) {
        v[i] = m->roll[i] * roll + m->pitch[i] * pitch + m->yaw[i] * yaw;
        if (v[i] < lo) lo = v[i];
        if (v[i] > hi) hi = v[i];
    }
    /* shift thrust so the spread fits in [0,1] if possible */
    float t = thrust;
    int sat = 0;
    float span = hi - lo;
    if (span > 1.0f) {                 /* demand exceeds authority: scale down */
        float k = 1.0f / span;
        for (int i = 0; i < m->n; i++) v[i] *= k;
        lo *= k; hi *= k; sat = 1;
    }
    if (t + lo < 0.0f) { t = -lo; sat = 1; }
    if (t + hi > 1.0f) { t = 1.0f - hi; sat = 1; }
    for (int i = 0; i < m->n; i++) out[i] = clampf(t + v[i], 0.0f, 1.0f);
    return sat;
}
