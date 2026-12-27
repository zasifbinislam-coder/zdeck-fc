#ifndef FC_BATT_H
#define FC_BATT_H

/* Battery from a power module's analogue outputs: voltage divider and current shunt amplifier.
 * Voltage is low-passed (motor and pump current make it jump), current integrated into mAh. */
typedef struct {
    float v_mult;        /* battery V per ADC V (divider ratio) */
    float a_per_v;       /* A per ADC V of the current output */
    float a_offset;      /* ADC V at zero current */
    float tau;           /* s, voltage smoothing */
    float v, a, mah;     /* filtered voltage, current, used charge */
    int   init;
} fc_batt;

void fc_batt_init(fc_batt *b, float v_mult, float a_per_v, float a_offset);
void fc_batt_update(fc_batt *b, float adc_v, float adc_i, float dt);

#endif
