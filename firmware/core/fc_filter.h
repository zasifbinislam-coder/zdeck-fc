#ifndef FC_FILTER_H
#define FC_FILTER_H

/* Second-order IIR (biquad) filters, RBJ cookbook. Changing the frequency keeps the filter
 * state, so a notch can follow motor RPM every loop without a jump in its output. */
typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
    int   bypass;
} fc_biquad;

void  fc_biquad_lpf(fc_biquad *f, float fs, float fc);            /* Butterworth low-pass */
void  fc_biquad_notch(fc_biquad *f, float fs, float f0, float q); /* q = f0 / bandwidth */
void  fc_biquad_reset(fc_biquad *f, float x);
float fc_biquad_apply(fc_biquad *f, float x);

#endif
