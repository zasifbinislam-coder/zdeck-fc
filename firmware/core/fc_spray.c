#include "fc_spray.h"

void fc_spray_init(fc_spray *s, float rate_lpha, float swath, float pump_max_lpm)
{
    s->rate_lpha = rate_lpha; s->swath = swath; s->pump_max_lpm = pump_max_lpm;
    fc_pid_init(&s->pid, 0.1f, 0.5f, 0.0f, 0.3f, 0.5f, 1.0f);
    s->tank_l = 0; s->dispensed_l = 0;
    s->target_lpm = 0; s->pump = 0; s->dry_t = 0; s->empty = 0;
}

void fc_spray_refill(fc_spray *s, float liters)
{
    s->tank_l = liters; s->empty = 0; s->dry_t = 0;
    fc_pid_reset(&s->pid);
}

float fc_spray_update(fc_spray *s, int on, float speed, float flow, float dt)
{
    float used = flow * dt / 60.0f;
    s->dispensed_l += used; s->tank_l -= used;

    /* L/ha * m/s * m -> L/min:  rate * speed * swath * 60 / 10000 */
    float tgt = (on && !s->empty && speed > 0.0f) ? s->rate_lpha * speed * s->swath * 0.006f : 0.0f;
    if (tgt > s->pump_max_lpm) tgt = s->pump_max_lpm;
    s->target_lpm = tgt;

    if (tgt < 0.01f) {
        s->pump = 0.0f; s->dry_t = 0.0f;
        fc_pid_reset(&s->pid);
        return 0.0f;
    }

    float cmd = tgt / s->pump_max_lpm + fc_pid_update(&s->pid, tgt, flow, dt, 0);
    cmd = cmd < 0.0f ? 0.0f : (cmd > 1.0f ? 1.0f : cmd);

    s->dry_t = (cmd > 0.1f && flow < 0.2f * tgt) ? s->dry_t + dt : 0.0f;
    if (s->dry_t > 1.0f) { s->empty = 1; cmd = 0.0f; fc_pid_reset(&s->pid); }

    s->pump = cmd;
    return cmd;
}
