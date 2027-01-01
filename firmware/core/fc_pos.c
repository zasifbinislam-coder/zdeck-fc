#include "fc_pos.h"
#include <math.h>

#define G 9.80665f

void fc_pos_init(fc_pos_ctrl *c)
{
    c->kp_pos = 0.8f; c->max_speed = 5.0f; c->max_tilt = 25.0f * 0.01745329252f;
    float amax = G * tanf(c->max_tilt);
    fc_pid_init(&c->vn, 2.0f, 0.5f, 0.0f, 0.6f*amax, amax, 1.0f);
    fc_pid_init(&c->ve, 2.0f, 0.5f, 0.0f, 0.6f*amax, amax, 1.0f);
}

fc_quat fc_pos_update_vel(fc_pos_ctrl *c, float vn_sp, float ve_sp, fc_vec3 vel, float yaw_sp, float dt)
{
    float amax = G * tanf(c->max_tilt);
    const float in0 = c->vn.integ, ie0 = c->ve.integ;
    float an = fc_pid_update(&c->vn, vn_sp, vel.x, dt, 0);
    float ae = fc_pid_update(&c->ve, ve_sp, vel.y, dt, 0);

    /* limit the total horizontal acceleration, keeping its direction */
    float am = sqrtf(an*an + ae*ae);
    if (am >= 0.999f*amax) {          /* one axis alone stops exactly at amax, in the PID */
        if (am > amax) { an *= amax/am; ae *= amax/am; }
        /* against the tilt limit the integrators may unwind but not grow; what they have
         * learned (the wind) is kept */
        if (fabsf(c->vn.integ) > fabsf(in0)) c->vn.integ = in0;
        if (fabsf(c->ve.integ) > fabsf(ie0)) c->ve.integ = ie0;
    }

    /* acceleration in the heading frame -> tilt. Nose down to go forward, right side down to go right. */
    float cy = cosf(yaw_sp), sy = sinf(yaw_sp);
    float afwd = cy*an + sy*ae, aright = -sy*an + cy*ae;
    float pitch = -atanf(afwd / G);
    float roll  =  atanf(aright * cosf(pitch) / G);
    return fc_quat_from_euler(roll, pitch, yaw_sp);
}

fc_quat fc_pos_update(fc_pos_ctrl *c, fc_vec3 pos_sp, fc_vec3 pos, fc_vec3 vel, float yaw_sp, float dt)
{
    float vn = c->kp_pos * (pos_sp.x - pos.x), ve = c->kp_pos * (pos_sp.y - pos.y);
    float vm = sqrtf(vn*vn + ve*ve);
    if (vm > c->max_speed) { vn *= c->max_speed/vm; ve *= c->max_speed/vm; }
    return fc_pos_update_vel(c, vn, ve, vel, yaw_sp, dt);
}
