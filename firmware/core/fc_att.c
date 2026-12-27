#include "fc_att.h"
#include <math.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

fc_quat fc_quat_identity(void) { fc_quat q = {1, 0, 0, 0}; return q; }

fc_quat fc_quat_mul(fc_quat a, fc_quat b)
{
    fc_quat r = {
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w };
    return r;
}

fc_quat fc_quat_conj(fc_quat q) { fc_quat r = {q.w, -q.x, -q.y, -q.z}; return r; }

fc_quat fc_quat_norm(fc_quat q)
{
    float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n < 1e-9f) return fc_quat_identity();
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
    return q;
}

fc_quat fc_quat_from_euler(float r, float p, float y)
{
    float cr = cosf(r*0.5f), sr = sinf(r*0.5f);
    float cp = cosf(p*0.5f), sp = sinf(p*0.5f);
    float cy = cosf(y*0.5f), sy = sinf(y*0.5f);
    fc_quat q = {
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy };
    return q;
}

void fc_quat_to_euler(fc_quat q, float *roll, float *pitch, float *yaw)
{
    *roll  = atan2f(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y));
    *pitch = asinf(clampf(2*(q.w*q.y - q.z*q.x), -1.0f, 1.0f));
    *yaw   = atan2f(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
}

fc_quat fc_quat_integrate(fc_quat q, fc_vec3 g, float dt)
{
    fc_quat w = {0, g.x, g.y, g.z};
    fc_quat dq = fc_quat_mul(q, w);
    q.w += 0.5f*dq.w*dt; q.x += 0.5f*dq.x*dt; q.y += 0.5f*dq.y*dt; q.z += 0.5f*dq.z*dt;
    return fc_quat_norm(q);
}

fc_vec3 fc_att_rate_setpoint(const fc_att_ctrl *c, fc_quat q_meas, fc_quat q_des)
{
    /* error expressed in body frame: q_err = conj(q_meas) * q_des */
    fc_quat e = fc_quat_mul(fc_quat_conj(q_meas), q_des);
    if (e.w < 0) { e.w = -e.w; e.x = -e.x; e.y = -e.y; e.z = -e.z; } /* shortest path */
    fc_vec3 r = { 2.0f*c->kp_rp*e.x, 2.0f*c->kp_rp*e.y, 2.0f*c->kp_y*e.z };
    r.x = clampf(r.x, -c->max_rate_rp, c->max_rate_rp);
    r.y = clampf(r.y, -c->max_rate_rp, c->max_rate_rp);
    r.z = clampf(r.z, -c->max_rate_y,  c->max_rate_y);
    return r;
}
