#include "fc_dshot.h"

uint16_t fc_dshot_value(int armed, float t)
{
    if (!armed) return 0;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return (uint16_t)(48 + (int)(t * 1999.0f + 0.5f));
}

static uint16_t crc4(uint16_t v12) { return (uint16_t)((v12 ^ (v12 >> 4) ^ (v12 >> 8)) & 0x0F); }

uint16_t fc_dshot_packet(uint16_t value, int telemetry, int bidir)
{
    uint16_t v = (uint16_t)(((value & 0x7FF) << 1) | (telemetry ? 1 : 0));
    uint16_t c = crc4(v);
    if (bidir) c = (uint16_t)(~c & 0x0F);
    return (uint16_t)(v << 4 | c);
}

int fc_dshot_unpack(uint16_t pkt, int bidir, uint16_t *value, int *telemetry)
{
    uint16_t v = pkt >> 4, c = crc4(v);
    if (bidir) c = (uint16_t)(~c & 0x0F);
    *value = v >> 1; *telemetry = v & 1;
    return (pkt & 0x0F) == c;
}

int fc_dshot_dma(uint16_t pkt, uint32_t timer_hz, int kbit, uint32_t *arr, uint32_t buf[FC_DSHOT_DMA_LEN])
{
    if (kbit <= 0) return -1;
    uint32_t period = (timer_hz + (uint32_t)kbit * 500u) / ((uint32_t)kbit * 1000u);
    if (period < 8 || period > 65536) return -1;        /* too coarse, or beyond a 16-bit timer */
    uint32_t one = (period * 3 + 2) / 4, zero = (period * 3 + 4) / 8;
    for (int i = 0; i < 16; i++) buf[i] = (pkt & (0x8000u >> i)) ? one : zero;
    buf[16] = buf[17] = 0;
    *arr = period - 1;
    return FC_DSHOT_DMA_LEN;
}

/* nibble -> 5-bit GCR (no more than two zeros in a row, so the line keeps toggling) */
static const uint8_t gcr_enc[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
                                    0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F};

static int gcr_dec(uint32_t q)
{
    for (int i = 0; i < 16; i++) if (gcr_enc[i] == q) return i;
    return -1;
}

int fc_dshot_decode_reply(uint32_t raw21, uint32_t *period_us)
{
    /* a 1 in the GCR word is a level change on the line */
    uint32_t gcr = (raw21 ^ (raw21 >> 1)) & 0xFFFFF;
    uint32_t f = 0;
    for (int i = 3; i >= 0; i--) {
        int nib = gcr_dec((gcr >> (5*i)) & 0x1F);
        if (nib < 0) return 0;
        f = f << 4 | (uint32_t)nib;
    }
    if (((f ^ (f >> 4) ^ (f >> 8) ^ (f >> 12)) & 0x0F) != 0x0F) return 0;
    uint32_t v = f >> 4;                 /* eee mmmmmmmmm: period = m << e */
    *period_us = v == 0x0FFF ? 0 : (v & 0x1FF) << (v >> 9);
    return 1;
}

uint32_t fc_dshot_encode_reply(uint32_t period_us)
{
    uint32_t v;
    if (period_us == 0) v = 0x0FFF;
    else {
        uint32_t e = 0, m = period_us;
        while (m > 0x1FF && e < 7) { m >>= 1; e++; }
        if (m > 0x1FF) m = 0x1FF;
        v = e << 9 | m;
    }
    uint32_t c = ~(v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
    uint32_t f = v << 4 | c, gcr = 0;
    for (int i = 3; i >= 0; i--) gcr = gcr << 5 | gcr_enc[(f >> (4*i)) & 0x0F];
    /* line levels: bit 20 = start level, every GCR 1 flips the level */
    uint32_t raw = 1u << 20, level = 1;
    for (int i = 19; i >= 0; i--) {
        level ^= (gcr >> i) & 1;
        raw |= level << i;
    }
    return raw;
}

int fc_dshot_edges_to_raw(const uint32_t *t, int n, float bit_ticks, uint32_t *raw21)
{
    if (n < 2 || bit_ticks <= 0.0f) return 0;
    uint32_t raw = 0;
    int bit = 20, level = 1;                 /* bit 20 = level after the opening edge */
    for (int i = 1; i < n; i++) {
        float run = (float)(t[i] - t[i-1]) / bit_ticks;     /* wraps safely: unsigned difference */
        int k = (int)(run + 0.5f);
        if (k < 1 || k > 3 || bit - k < -1) return 0;
        for (int j = 0; j < k; j++, bit--) if (bit >= 0) raw |= (uint32_t)level << bit;
        level ^= 1;
    }
    for (; bit >= 0; bit--) raw |= (uint32_t)level << bit;  /* the line rests after the last edge */
    *raw21 = raw;
    return 1;
}

float fc_dshot_rotor_hz(uint32_t period_us, int poles)
{
    if (period_us == 0 || poles < 2) return 0.0f;
    return 1e6f / (float)period_us / (float)(poles / 2);
}
