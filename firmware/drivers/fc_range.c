#include "fc_range.h"
#include <string.h>

void fc_range_tf_init(fc_range_tf *p, float min_m, float max_m)
{
    memset(p, 0, sizeof *p);
    p->min_m = min_m; p->max_m = max_m; p->min_strength = 100;
}

int fc_range_tf_parse(fc_range_tf *p, uint8_t c, uint32_t t_us, fc_range_sample *out)
{
    if (p->n < 2) {
        if (c == 0x59) p->b[p->n++] = c;
        else p->n = 0;
        return 0;
    }
    p->b[p->n++] = c;
    if (p->n < 9) return 0;
    p->n = 0;

    uint8_t sum = 0;
    for (int i = 0; i < 8; i++) sum = (uint8_t)(sum + p->b[i]);
    if (sum != p->b[8]) {
        p->bad_ck++;
        /* the header may have been a pair of 0x59 data bytes: restart on a trailing 0x59 */
        if (p->b[8] == 0x59) { p->b[0] = 0x59; p->n = 1; }
        return 0;
    }
    p->good++;
    uint16_t dist = (uint16_t)(p->b[2] | p->b[3] << 8), str = (uint16_t)(p->b[4] | p->b[5] << 8);
    p->temp_c = (float)(p->b[6] | p->b[7] << 8) / 8.0f - 256.0f;
    out->m = (float)dist * 0.01f;
    out->strength = (float)str;
    out->t_us = t_us;
    out->valid = str >= p->min_strength && str != 0xFFFF && out->m >= p->min_m && out->m <= p->max_m;
    return 1;
}
