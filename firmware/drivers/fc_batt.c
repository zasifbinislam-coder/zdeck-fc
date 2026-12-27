#include "fc_batt.h"

void fc_batt_init(fc_batt *b, float v_mult, float a_per_v, float a_offset)
{
    b->v_mult = v_mult; b->a_per_v = a_per_v; b->a_offset = a_offset;
    b->tau = 0.5f; b->v = b->a = b->mah = 0.0f; b->init = 0;
}

void fc_batt_update(fc_batt *b, float adc_v, float adc_i, float dt)
{
    float v = adc_v * b->v_mult, a = (adc_i - b->a_offset) * b->a_per_v;
    if (a < 0.0f) a = 0.0f;
    if (!b->init) { b->v = v; b->a = a; b->init = 1; }
    float k = dt / (b->tau + dt);
    b->v += (v - b->v) * k;
    b->a += (a - b->a) * k;
    b->mah += a * dt / 3.6f;                       /* A*s -> mAh */
}
