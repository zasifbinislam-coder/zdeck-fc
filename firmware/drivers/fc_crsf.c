#include "fc_crsf.h"
#include <string.h>

#define CRSF_ADDR_FC     0xC8
#define CRSF_ADDR_RX     0xEC
#define CRSF_ADDR_SYNC   0xEE
#define T_LINK           0x14
#define T_CHANNELS       0x16

void fc_crsf_init(fc_crsf *c) { memset(c, 0, sizeof *c); }

uint8_t fc_crsf_crc8(const uint8_t *p, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) crc = (uint8_t)(crc & 0x80 ? (crc << 1) ^ 0xD5 : crc << 1);
    }
    return crc;
}

/* 172..1811 <-> 988..2012 us (the mapping OpenTX/EdgeTX and the ELRS receivers use) */
static uint16_t to_us(unsigned v) { return (uint16_t)(988 + ((int)v - 172) * 1024 / 1639); }
static unsigned from_us(uint16_t us) { int v = 172 + ((int)us - 988) * 1639 / 1024; return (unsigned)(v < 0 ? 0 : (v > 2047 ? 2047 : v)); }

static void decode(fc_crsf *c, const uint8_t *pl, uint32_t t)
{
    uint32_t acc = 0; int bits = 0, k = 0;
    for (int i = 0; i < 22 && k < FC_CRSF_CH; i++) {
        acc |= (uint32_t)pl[i] << bits; bits += 8;
        while (bits >= 11 && k < FC_CRSF_CH) { c->ch_us[k++] = to_us(acc & 0x7FF); acc >>= 11; bits -= 11; }
    }
    c->t_ch_us = t; c->have_ch = 1;
}

static int is_addr(uint8_t b) { return b == CRSF_ADDR_FC || b == CRSF_ADDR_SYNC || b == CRSF_ADDR_RX; }

/* drop the current start byte and restart at the next address byte already buffered,
 * so a false start or a damaged frame does not swallow the frame behind it */
static void resync(fc_crsf *c, uint32_t t)
{
    int n = c->n;
    uint8_t tmp[64];
    memcpy(tmp, c->buf, (size_t)n);
    c->n = 0;
    for (int i = 1; i < n; i++) {
        if (c->n == 0 && !is_addr(tmp[i])) continue;
        fc_crsf_parse(c, tmp[i], t);
    }
}

int fc_crsf_parse(fc_crsf *c, uint8_t b, uint32_t t)
{
    if (c->n == 0) {                                      /* wait for an address byte */
        if (is_addr(b)) c->buf[c->n++] = b;
        return 0;
    }
    c->buf[c->n++] = b;
    if (c->n == 2 && (b < 2 || b > 62)) { c->bad_len++; resync(c, t); return 0; }
    if (c->n < c->buf[1] + 2) return 0;

    int len = c->buf[1];                                  /* complete: type .. crc */
    if (fc_crsf_crc8(c->buf + 2, len - 1) != c->buf[len + 1]) { c->bad_crc++; resync(c, t); return 0; }
    c->n = 0;
    c->frames++;
    uint8_t type = c->buf[2];
    if (type == T_CHANNELS && len == 24) decode(c, c->buf + 3, t);
    else if (type == T_LINK && len >= 12) { c->rssi_dbm_neg = c->buf[3]; c->lq = c->buf[5]; c->snr = (int8_t)c->buf[6]; }
    return type;
}

int fc_crsf_build_channels(const uint16_t ch[FC_CRSF_CH], uint8_t out[26])
{
    memset(out, 0, 26);
    out[0] = CRSF_ADDR_FC; out[1] = 24; out[2] = T_CHANNELS;
    uint32_t acc = 0; int bits = 0, o = 3;
    for (int k = 0; k < FC_CRSF_CH; k++) {
        acc |= (uint32_t)from_us(ch[k]) << bits; bits += 11;
        while (bits >= 8) { out[o++] = (uint8_t)acc; acc >>= 8; bits -= 8; }
    }
    out[25] = fc_crsf_crc8(out + 2, 23);
    return 26;
}

/* ---- mapping ---- */

void fc_rc_map_default(fc_rc_map *m)
{
    m->roll = 0; m->pitch = 1; m->throttle = 2; m->yaw = 3;      /* AETR */
    m->arm = 4; m->mode = 5; m->rtl = 6; m->kill = 7;
    m->mode_pos[0] = FC_MODE_ALTHOLD; m->mode_pos[1] = FC_MODE_LOITER; m->mode_pos[2] = FC_MODE_AUTO;
    m->deadband = 0.03f;
    m->timeout_us = 500000;                                       /* vehicle adds its own 0.5 s */
}

static float stick(uint16_t us, float db)
{
    float x = ((float)us - 1500.0f) / 500.0f;
    x = x < -1 ? -1 : (x > 1 ? 1 : x);
    if (x > -db && x < db) return 0.0f;
    return x > 0 ? (x - db) / (1 - db) : (x + db) / (1 - db);
}

void fc_rc_apply(const fc_rc_map *m, const uint16_t ch[FC_CRSF_CH], int have, uint32_t age, fc_inputs *in)
{
    in->rc_ok = have && age < m->timeout_us;
    if (!in->rc_ok) return;                                       /* keep last values; vehicle ignores them */
    in->roll = stick(ch[m->roll], m->deadband);
    in->pitch = -stick(ch[m->pitch], m->deadband);                /* stick forward = nose down = pitch - */
    in->yaw = stick(ch[m->yaw], m->deadband);
    float t = ((float)ch[m->throttle] - 1000.0f) / 1000.0f;
    in->throttle = t < 0 ? 0 : (t > 1 ? 1 : t);
    in->arm = m->arm >= 0 && ch[m->arm] > 1700;
    in->kill = m->kill >= 0 && ch[m->kill] > 1700;
    if (m->mode >= 0) {
        uint16_t v = ch[m->mode];
        in->mode = m->mode_pos[v < 1300 ? 0 : (v < 1700 ? 1 : 2)];
    }
    if (m->rtl >= 0 && ch[m->rtl] > 1700) in->mode = FC_MODE_RTL;
}
