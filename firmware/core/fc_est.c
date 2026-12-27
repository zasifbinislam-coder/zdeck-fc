#include "fc_est.h"
#include <math.h>

static float wrap_pi(float a)
{
    while (a >  3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

void fc_mahony_init(fc_mahony *m, float kp, float ki, float kp_mag)
{
    m->q = fc_quat_identity();
    m->bias.x = m->bias.y = m->bias.z = 0;
    m->kp = kp; m->ki = ki; m->kp_mag = kp_mag;
    m->g = 9.80665f; m->accel_gate = 0.15f; m->accel_ok = 0;
}

void fc_gyrocal_start(fc_gyrocal *c) { c->n = 0; c->sum.x = c->sum.y = c->sum.z = 0; }

void fc_gyrocal_add(fc_gyrocal *c, fc_vec3 g)
{
    if (c->n == 0) { c->lo = g; c->hi = g; }
    if (g.x < c->lo.x) c->lo.x = g.x;
    if (g.y < c->lo.y) c->lo.y = g.y;
    if (g.z < c->lo.z) c->lo.z = g.z;
    if (g.x > c->hi.x) c->hi.x = g.x;
    if (g.y > c->hi.y) c->hi.y = g.y;
    if (g.z > c->hi.z) c->hi.z = g.z;
    c->sum.x += g.x; c->sum.y += g.y; c->sum.z += g.z;
    c->n++;
}

int fc_gyrocal_finish(const fc_gyrocal *c, float max_spread, fc_vec3 *bias)
{
    if (c->n < 100) return 0;
    if (c->hi.x - c->lo.x > max_spread || c->hi.y - c->lo.y > max_spread ||
        c->hi.z - c->lo.z > max_spread) return 0;      /* vehicle was moving */
    bias->x = c->sum.x / (float)c->n;
    bias->y = c->sum.y / (float)c->n;
    bias->z = c->sum.z / (float)c->n;
    return 1;
}

void fc_linfit3_start(fc_linfit3 *f)
{
    f->n = f->sx = f->sxx = 0;
    for (int i = 0; i < 3; i++) f->sy[i] = f->sxy[i] = 0;
}

void fc_linfit3_add(fc_linfit3 *f, float x, fc_vec3 y)
{
    double yv[3] = {y.x, y.y, y.z};
    f->n += 1; f->sx += x; f->sxx += (double)x * x;
    for (int i = 0; i < 3; i++) { f->sy[i] += yv[i]; f->sxy[i] += (double)x * yv[i]; }
}

int fc_linfit3_slope(const fc_linfit3 *f, fc_vec3 *k)
{
    if (f->n < 10) return 0;
    double var = f->sxx - f->sx * f->sx / f->n;
    if (var < 1e-3 * f->n) return 0;     /* input spread under ~0.03: no usable slope */
    double s[3];
    for (int i = 0; i < 3; i++) s[i] = (f->sxy[i] - f->sx * f->sy[i] / f->n) / var;
    k->x = (float)s[0]; k->y = (float)s[1]; k->z = (float)s[2];
    return 1;
}

float fc_mag_heading(float roll, float pitch, fc_vec3 m)
{
    float sr = sinf(roll), cr = cosf(roll), sp = sinf(pitch), cp = cosf(pitch);
    float mx = m.x*cp + m.y*sr*sp + m.z*cr*sp;
    float my = m.y*cr - m.z*sr;
    return atan2f(-my, mx);
}

void fc_mahony_align(fc_mahony *m, fc_vec3 a, const fc_vec3 *mag)
{
    /* at rest accel = -gravity in FRD, so roll/pitch from the up vector */
    float roll  = atan2f(-a.y, -a.z);
    float pitch = atan2f(a.x, sqrtf(a.y*a.y + a.z*a.z));
    float yaw   = mag ? fc_mag_heading(roll, pitch, *mag) : 0.0f;
    m->q = fc_quat_from_euler(roll, pitch, yaw);
    m->bias.x = m->bias.y = m->bias.z = 0;
}

void fc_mahony_update(fc_mahony *m, fc_vec3 gyro, fc_vec3 a, const fc_vec3 *mag, float dt)
{
    fc_quat q = m->q;
    fc_vec3 e = {0, 0, 0};

    /* body-frame "down" unit vector from current attitude */
    fc_vec3 down = {
        2.0f*(q.x*q.z - q.w*q.y),
        2.0f*(q.y*q.z + q.w*q.x),
        q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z };

    float an = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z);
    m->accel_ok = 0;
    if (an > 1e-3f && fabsf(an - m->g) < m->accel_gate * m->g) {
        /* measured "up" = a/|a|; estimated up = -down; error = up_meas x up_est */
        fc_vec3 u = {a.x/an, a.y/an, a.z/an};
        fc_vec3 ue = {-down.x, -down.y, -down.z};
        e.x = u.y*ue.z - u.z*ue.y;
        e.y = u.z*ue.x - u.x*ue.z;
        e.z = u.x*ue.y - u.y*ue.x;
        m->accel_ok = 1;
    }

    if (mag) {
        float r, p, y;
        fc_quat_to_euler(q, &r, &p, &y);
        float ye = wrap_pi(fc_mag_heading(r, p, *mag) - y);     /* yaw error, rad */
        /* yaw is a rotation about world down; scaled so the applied rate is kp_mag * ye */
        float k = ye * m->kp_mag / (m->kp > 1e-6f ? m->kp : 1.0f);
        e.x += down.x * k;
        e.y += down.y * k;
        e.z += down.z * k;
    }

    if (m->accel_ok || mag) {
        m->bias.x -= m->ki * e.x * dt;
        m->bias.y -= m->ki * e.y * dt;
        m->bias.z -= m->ki * e.z * dt;
    }

    fc_vec3 g = {
        gyro.x - m->bias.x + m->kp * e.x,
        gyro.y - m->bias.y + m->kp * e.y,
        gyro.z - m->bias.z + m->kp * e.z };
    m->q = fc_quat_integrate(q, g, dt);
}
