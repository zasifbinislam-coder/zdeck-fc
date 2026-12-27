#ifndef FC_RANGE_H
#define FC_RANGE_H

#include <stdint.h>

/* Downward range sensor -> one generic sample type the terrain-following code consumes.
 * Parser here: Benewake TF-series lidar (TFmini / TF02 / TF03) default 9-byte UART frame:
 *   0x59 0x59 dist_L dist_H strength_L strength_H temp_L temp_H checksum(low byte of sum of 8)
 * Agricultural mmWave radars (e.g. Nanoradar NRA24, the radars on ag airframes) use a different
 * frame (CAN-style IDs over UART); they need their own parser written from their datasheet and
 * should produce the same fc_range_sample. */

typedef struct {
    float    m;          /* slant range along the sensor axis, m (tilt is corrected by the user) */
    int      valid;      /* inside the sensor's range and signal strong enough */
    uint32_t t_us;       /* time the frame finished arriving */
    float    strength;
} fc_range_sample;

typedef struct {
    uint8_t  b[9];
    int      n;
    float    min_m, max_m;
    uint16_t min_strength;   /* TFmini: below 100 (or 65535 = saturated) is unreliable */
    float    temp_c;
    unsigned good, bad_ck;
} fc_range_tf;

void fc_range_tf_init(fc_range_tf *p, float min_m, float max_m);
/* Returns 1 when a frame completed and *out was written (check out->valid). */
int  fc_range_tf_parse(fc_range_tf *p, uint8_t byte, uint32_t t_us, fc_range_sample *out);

#endif
