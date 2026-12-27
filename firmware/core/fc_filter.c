#include "fc_filter.h"
#include <math.h>

static void set(fc_biquad *f, float b0, float b1, float b2, float a0, float a1, float a2)
{
    f->b0 = b0/a0; f->b1 = b1/a0; f->b2 = b2/a0; f->a1 = a1/a0; f->a2 = a2/a0;
}

void fc_biquad_lpf(fc_biquad *f, float fs, float fc)
{
    f->bypass = !(fc > 0.0f && fc < 0.45f*fs);
    if (f->bypass) return;
    float w = 6.28318531f * fc / fs, c = cosf(w), al = sinf(w) / (2.0f * 0.70710678f);
    set(f, (1-c)*0.5f, 1-c, (1-c)*0.5f, 1+al, -2*c, 1-al);
}

void fc_biquad_notch(fc_biquad *f, float fs, float f0, float q)
{
    f->bypass = !(f0 > 0.0f && f0 < 0.45f*fs && q > 0.0f);
    if (f->bypass) return;
    float w = 6.28318531f * f0 / fs, c = cosf(w), al = sinf(w) / (2.0f * q);
    set(f, 1, -2*c, 1, 1+al, -2*c, 1-al);
}

void fc_biquad_reset(fc_biquad *f, float x) { f->x1 = f->x2 = f->y1 = f->y2 = x; }

float fc_biquad_apply(fc_biquad *f, float x)
{
    if (f->bypass) { f->x2 = f->x1; f->x1 = x; f->y2 = f->y1; f->y1 = x; return x; }
    float y = f->b0*x + f->b1*f->x1 + f->b2*f->x2 - f->a1*f->y1 - f->a2*f->y2;
    f->x2 = f->x1; f->x1 = x; f->y2 = f->y1; f->y1 = y;
    return y;
}
