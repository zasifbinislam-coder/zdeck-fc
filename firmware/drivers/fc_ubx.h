#ifndef FC_UBX_H
#define FC_UBX_H

#include <stdint.h>

/* u-blox UBX protocol (F9P / M9 / M10): byte-stream parser, NAV-PVT and NAV-RELPOSNED
 * decoding, and frame / CFG-VALSET builders. Feed every received UART byte to fc_ubx_parse. */

#define FC_UBX_MAX 512           /* longest payload accepted; longer = treated as garbage */

typedef struct {
    int      state;
    uint8_t  cls, id;
    uint16_t len, idx;
    uint8_t  cka, ckb;
    uint8_t  buf[FC_UBX_MAX];
    unsigned good, bad_ck, too_long;
} fc_ubx_parser;

void fc_ubx_init(fc_ubx_parser *p);
/* Returns 1 when a complete, checksum-valid message is in p->cls / p->id / p->buf / p->len.
 * It stays there until the next byte is fed. */
int  fc_ubx_parse(fc_ubx_parser *p, uint8_t b);

typedef struct {
    uint32_t itow_ms;
    uint8_t  fix_type;           /* 0 none, 2 2D, 3 3D, 4 GNSS+DR, 5 time only */
    uint8_t  fix_ok;             /* flags.gnssFixOK: inside the configured accuracy masks */
    uint8_t  diff;               /* differential corrections applied */
    uint8_t  carr;               /* RTK: 0 none, 1 float, 2 fixed */
    uint8_t  num_sv;
    double   lat_deg, lon_deg;
    float    h_ell, h_msl;       /* m */
    float    vel_n, vel_e, vel_d;/* m/s */
    float    h_acc, v_acc, s_acc;/* m, m, m/s (1 sigma estimates) */
    float    pdop;
} fc_ubx_pvt;

typedef struct {
    uint32_t itow_ms;
    float    n, e, d, length;    /* m, base (moving-base antenna) -> rover antenna */
    float    heading;            /* rad, of that vector, -pi..pi. Subtract the antenna mounting angle */
    float    acc_heading;        /* rad, 1 sigma */
    float    acc_length;         /* m */
    uint8_t  fix_ok, diff, rel_valid, carr, heading_valid, moving, ref_pos_miss, ref_obs_miss;
} fc_ubx_relpos;

#define FC_UBX_NAV 0x01
#define FC_UBX_NAV_PVT 0x07
#define FC_UBX_NAV_RELPOSNED 0x3C
#define FC_UBX_CFG 0x06
#define FC_UBX_CFG_VALSET 0x8A
#define FC_UBX_ACK 0x05

/* Return 1 if the parser holds that message with the expected length, and fill *o. */
int fc_ubx_decode_pvt(const fc_ubx_parser *p, fc_ubx_pvt *o);
int fc_ubx_decode_relpos(const fc_ubx_parser *p, fc_ubx_relpos *o);   /* version 1 (F9) only */

/* Build a complete frame. Returns its length, or -1 if `cap` is too small. */
int fc_ubx_frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out, int cap);

/* CFG-VALSET (generation 9+ configuration). Value size comes from the key ID bits 30:28. */
#define FC_UBX_LAYER_RAM   1
#define FC_UBX_LAYER_BBR   2
#define FC_UBX_LAYER_FLASH 4
typedef struct { uint8_t pl[4 + 64*12]; int len, n; } fc_ubx_valset;
void fc_ubx_valset_begin(fc_ubx_valset *v, uint8_t layers);
int  fc_ubx_valset_add(fc_ubx_valset *v, uint32_t key, uint64_t value);   /* 0 ok, -1 full / bad key */
int  fc_ubx_valset_frame(const fc_ubx_valset *v, uint8_t *out, int cap);

/* A few keys this firmware sets. VERIFY all against the F9P interface description. */
#define FC_UBX_KEY_RATE_MEAS            0x30210001u   /* U2, ms between measurements */
#define FC_UBX_KEY_NAVSPG_DYNMODEL      0x20110021u   /* E1, 6 = airborne <1 g */
#define FC_UBX_KEY_UART1_BAUDRATE       0x40520001u   /* U4 */
#define FC_UBX_KEY_MSGOUT_NAV_PVT_UART1 0x20910007u   /* U1, output rate per epoch */
#define FC_UBX_KEY_MSGOUT_RELPOSNED_UART1 0x2091008Eu /* U1 */

#endif
