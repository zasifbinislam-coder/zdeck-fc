#include "fc_ubx.h"
#include <string.h>

#define SYNC1 0xB5
#define SYNC2 0x62

void fc_ubx_init(fc_ubx_parser *p) { memset(p, 0, sizeof *p); }

static void ck(fc_ubx_parser *p, uint8_t b) { p->cka = (uint8_t)(p->cka + b); p->ckb = (uint8_t)(p->ckb + p->cka); }

/* lost step: a sync byte can start the next frame straight away */
static void resync(fc_ubx_parser *p, uint8_t b) { p->state = b == SYNC1 ? 1 : 0; }

int fc_ubx_parse(fc_ubx_parser *p, uint8_t b)
{
    switch (p->state) {
    case 0: if (b == SYNC1) p->state = 1; return 0;
    case 1: p->state = b == SYNC2 ? 2 : (b == SYNC1 ? 1 : 0); return 0;
    case 2: p->cls = b; p->cka = p->ckb = 0; ck(p, b); p->state = 3; return 0;
    case 3: p->id = b; ck(p, b); p->state = 4; return 0;
    case 4: p->len = b; ck(p, b); p->state = 5; return 0;
    case 5:
        p->len |= (uint16_t)(b << 8); ck(p, b); p->idx = 0;
        if (p->len > FC_UBX_MAX) { p->too_long++; resync(p, b); return 0; }
        p->state = p->len ? 6 : 7;
        return 0;
    case 6:
        p->buf[p->idx++] = b; ck(p, b);
        if (p->idx >= p->len) p->state = 7;
        return 0;
    case 7:
        if (b != p->cka) { p->bad_ck++; resync(p, b); return 0; }
        p->state = 8; return 0;
    default:
        if (b != p->ckb) { p->bad_ck++; resync(p, b); return 0; }
        p->state = 0; p->good++;
        return 1;
    }
}

static uint32_t u32(const uint8_t *b) { return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24; }
static int32_t  i32(const uint8_t *b) { return (int32_t)u32(b); }
static uint16_t u16(const uint8_t *b) { return (uint16_t)(b[0] | b[1] << 8); }

#define DEG2RAD 0.017453292519943295

int fc_ubx_decode_pvt(const fc_ubx_parser *p, fc_ubx_pvt *o)
{
    if (p->cls != FC_UBX_NAV || p->id != FC_UBX_NAV_PVT || p->len != 92) return 0;
    const uint8_t *b = p->buf;
    o->itow_ms  = u32(b + 0);
    o->fix_type = b[20];
    o->fix_ok   = b[21] & 1;
    o->diff     = (b[21] >> 1) & 1;
    o->carr     = (b[21] >> 6) & 3;
    o->num_sv   = b[23];
    o->lon_deg  = i32(b + 24) * 1e-7;
    o->lat_deg  = i32(b + 28) * 1e-7;
    o->h_ell    = (float)i32(b + 32) * 1e-3f;
    o->h_msl    = (float)i32(b + 36) * 1e-3f;
    o->h_acc    = (float)u32(b + 40) * 1e-3f;
    o->v_acc    = (float)u32(b + 44) * 1e-3f;
    o->vel_n    = (float)i32(b + 48) * 1e-3f;
    o->vel_e    = (float)i32(b + 52) * 1e-3f;
    o->vel_d    = (float)i32(b + 56) * 1e-3f;
    o->s_acc    = (float)u32(b + 68) * 1e-3f;
    o->pdop     = (float)u16(b + 76) * 0.01f;
    return 1;
}

int fc_ubx_decode_relpos(const fc_ubx_parser *p, fc_ubx_relpos *o)
{
    if (p->cls != FC_UBX_NAV || p->id != FC_UBX_NAV_RELPOSNED || p->len != 64 || p->buf[0] != 1) return 0;
    const uint8_t *b = p->buf;
    o->itow_ms = u32(b + 4);
    /* cm part + 0.1 mm high-precision part */
    o->n      = (float)(i32(b + 8)  * 1e-2 + (int8_t)b[32] * 1e-4);
    o->e      = (float)(i32(b + 12) * 1e-2 + (int8_t)b[33] * 1e-4);
    o->d      = (float)(i32(b + 16) * 1e-2 + (int8_t)b[34] * 1e-4);
    o->length = (float)(i32(b + 20) * 1e-2 + (int8_t)b[35] * 1e-4);
    double h = i32(b + 24) * 1e-5;
    if (h > 180.0) h -= 360.0;
    o->heading     = (float)(h * DEG2RAD);
    o->acc_length  = (float)u32(b + 48) * 1e-4f;
    o->acc_heading = (float)(u32(b + 52) * 1e-5 * DEG2RAD);
    uint32_t f = u32(b + 60);
    o->fix_ok        = f & 1;
    o->diff          = (f >> 1) & 1;
    o->rel_valid     = (f >> 2) & 1;
    o->carr          = (f >> 3) & 3;
    o->moving        = (f >> 5) & 1;
    o->ref_pos_miss  = (f >> 6) & 1;
    o->ref_obs_miss  = (f >> 7) & 1;
    o->heading_valid = (f >> 8) & 1;
    return 1;
}

int fc_ubx_frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out, int cap)
{
    if (cap < len + 8) return -1;
    out[0] = SYNC1; out[1] = SYNC2; out[2] = cls; out[3] = id;
    out[4] = (uint8_t)(len & 0xFF); out[5] = (uint8_t)(len >> 8);
    if (len) memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a = (uint8_t)(a + out[i]); b = (uint8_t)(b + a); }
    out[6 + len] = a; out[7 + len] = b;
    return len + 8;
}

void fc_ubx_valset_begin(fc_ubx_valset *v, uint8_t layers)
{
    memset(v, 0, sizeof *v);
    v->pl[0] = 0;          /* version */
    v->pl[1] = layers;
    v->len = 4;            /* + 2 reserved bytes */
}

int fc_ubx_valset_add(fc_ubx_valset *v, uint32_t key, uint64_t value)
{
    static const int size[8] = {0, 1, 1, 2, 4, 8, 0, 0};   /* by key bits 30:28 (1 = single bit) */
    int n = size[(key >> 28) & 7];
    if (!n || v->n >= 64 || v->len + 4 + n > (int)sizeof v->pl) return -1;
    for (int i = 0; i < 4; i++) v->pl[v->len++] = (uint8_t)(key >> (8*i));
    for (int i = 0; i < n; i++) v->pl[v->len++] = (uint8_t)(value >> (8*i));
    v->n++;
    return 0;
}

int fc_ubx_valset_frame(const fc_ubx_valset *v, uint8_t *out, int cap)
{
    return fc_ubx_frame(FC_UBX_CFG, FC_UBX_CFG_VALSET, v->pl, (uint16_t)v->len, out, cap);
}
