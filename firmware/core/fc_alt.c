#include "fc_alt.h"

void fc_alt_init(fc_alt_ctrl *c, float hover_guess)
{
    c->kp_pos = 1.0f; c->max_climb = 3.0f; c->max_descend = 2.0f;
    c->hover = hover_guess;
    fc_pid_init(&c->vel, 0.25f, 0.15f, 0.0f, 0.3f, 0.4f, 1.0f);
}

float fc_alt_update(fc_alt_ctrl *c, float alt_sp, float alt, float climb,
                    fc_quat q, float dt, int freeze_i)
{
    return fc_alt_update_ff(c, alt_sp, 0.0f, alt, climb, q, dt, freeze_i);
}

float fc_alt_update_ff(fc_alt_ctrl *c, float alt_sp, float climb_ff, float alt, float climb,
                       fc_quat q, float dt, int freeze_i)
{
    float vsp = c->kp_pos * (alt_sp - alt) + climb_ff;
    if (vsp >  c->max_climb)   vsp =  c->max_climb;
    if (vsp < -c->max_descend) vsp = -c->max_descend;
    return fc_alt_update_rate(c, vsp, climb, q, dt, freeze_i);
}

float fc_alt_update_rate(fc_alt_ctrl *c, float climb_sp, float climb,
                         fc_quat q, float dt, int freeze_i)
{
    float t = c->hover + fc_pid_update(&c->vel, climb_sp, climb, dt, freeze_i);

    /* only cos(tilt) of the thrust points up; limit the boost to 2x (60 deg) */
    float ct = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;
    if (ct < 0.5f) ct = 0.5f;
    t /= ct;
    return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
}
