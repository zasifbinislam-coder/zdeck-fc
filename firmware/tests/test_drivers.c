/* Device drivers against fake devices and known values: ICM-42688-P (register map + FIFO),
 * MS5611 (command set + datasheet example), UBX, DShot, TF rangefinder, WGS-84 <-> NED. */
#include "../drivers/fc_icm42688.h"
#include "../drivers/fc_ms5611.h"
#include "../drivers/fc_ubx.h"
#include "../drivers/fc_dshot.h"
#include "../drivers/fc_range.h"
#include "../drivers/fc_geo.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static uint32_t now_us = 0;
static void fake_delay(void *ctx, uint32_t us) { (void)ctx; now_us += us; }
static uint32_t fake_time(void *ctx) { (void)ctx; return now_us; }

/* ---------------- fake ICM-42688-P ---------------- */
typedef struct {
    uint8_t reg[128];
    uint8_t fifo[8192];
    int     head, len;
    int     ignore_writes;       /* simulate a part that does not take configuration */
} fake_icm;

static void icm_defaults(fake_icm *f)
{
    memset(f->reg, 0, sizeof f->reg);
    f->reg[0x75] = 0x47; f->reg[0x4C] = 0x30;
    f->head = f->len = 0;
}

static uint8_t icm_rd(fake_icm *f, uint8_t a)
{
    if (a == 0x2E) return (uint8_t)(f->len >> 8);
    if (a == 0x2F) return (uint8_t)(f->len & 0xFF);
    if (a == 0x30) {
        if (!f->len) return 0x80;                        /* empty marker */
        uint8_t v = f->fifo[f->head]; f->head = (f->head + 1) % (int)sizeof f->fifo; f->len--;
        return v;
    }
    return f->reg[a & 0x7F];
}

static void icm_wr(fake_icm *f, uint8_t a, uint8_t v)
{
    if (a == 0x11 && (v & 1)) { icm_defaults(f); return; }
    if (a == 0x4B && (v & 2)) { f->head = f->len = 0; return; }
    if (f->ignore_writes) return;
    f->reg[a & 0x7F] = v;
}

static int icm_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    fake_icm *f = ctx;
    uint8_t a = tx[0] & 0x7F;
    int rd = tx[0] & 0x80;
    if (rx) rx[0] = 0;
    for (unsigned i = 1; i < len; i++) {
        if (rd) { uint8_t v = icm_rd(f, a); if (rx) rx[i] = v; }
        else icm_wr(f, a, tx[i]);
        if (a != 0x30) a++;                              /* FIFO_DATA does not auto-increment */
    }
    return 0;
}

static void push16(fake_icm *f, uint8_t b)
{
    int tail = (f->head + f->len) % (int)sizeof f->fifo;
    f->fifo[tail] = b; f->len++;
}

static void icm_packet(fake_icm *f, uint8_t hdr, const int16_t a[3], const int16_t g[3], int8_t t, uint16_t ts)
{
    push16(f, hdr);
    for (int i = 0; i < 3; i++) { push16(f, (uint8_t)((uint16_t)a[i] >> 8)); push16(f, (uint8_t)a[i]); }
    for (int i = 0; i < 3; i++) { push16(f, (uint8_t)((uint16_t)g[i] >> 8)); push16(f, (uint8_t)g[i]); }
    push16(f, (uint8_t)t); push16(f, (uint8_t)(ts >> 8)); push16(f, (uint8_t)ts);
}

static void test_icm(void)
{
    static fake_icm f;
    icm_defaults(&f);
    fc_spi_dev dev = {&f, icm_xfer, fake_delay, fake_time};
    fc_icm42688 s;

    CHECK(fc_icm42688_init(&s, &dev, 8000) == 0);
    CHECK(f.reg[0x4F] == 0x03 && f.reg[0x50] == 0x03);   /* 2000 dps / 16 g, 8 kHz */
    CHECK(f.reg[0x4E] == 0x0F && f.reg[0x16] == 0x40 && f.reg[0x5F] == 0x07);
    fc_icm42688 s2;
    CHECK(fc_icm42688_init(&s2, &dev, 2000) == 0 && f.reg[0x4F] == 0x05);

    /* wrong part / stuck bus */
    f.reg[0x75] = 0x12;
    CHECK(fc_icm42688_init(&s2, &dev, 8000) == -1);
    icm_defaults(&f);
    f.ignore_writes = 1;
    CHECK(fc_icm42688_init(&s2, &dev, 8000) == -3);
    f.ignore_writes = 0;
    CHECK(fc_icm42688_init(&s, &dev, 8000) == 0);

    /* mounted rotated 90 deg in yaw: sensor x -> board y, sensor y -> board -x */
    const float r[3][3] = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}};
    fc_icm42688_set_rotation(&s, r);

    static fc_icm_sample out[256];
    int16_t a1[3] = {2048, 0, -2048}, g1[3] = {0, 0, 164};   /* 1 g on x, -1 g on z, 10 dps yaw */
    icm_packet(&f, 0x68, a1, g1, 21, 1234);                   /* temp 21/2.07+25 = 35.1 C */
    int n = fc_icm42688_read_fifo(&s, out, 256);
    CHECK(n == 1);
    CHECK(NEAR(out[0].accel.x, 0, 1e-4) && NEAR(out[0].accel.y, 9.80665, 1e-3) && NEAR(out[0].accel.z, -9.80665, 1e-3));
    CHECK(NEAR(out[0].gyro.z, 10.0 * 0.01745329, 1e-5));
    CHECK(NEAR(out[0].temp_c, 35.14, 0.01) && out[0].ts == 1234 && !out[0].clipped);

    /* 100 samples (several SPI bursts), two of them clipped */
    for (int i = 0; i < 100; i++) {
        int16_t a[3] = {(int16_t)i, 0, 0}, g[3] = {0, (int16_t)(i == 10 ? 32767 : 0), (int16_t)(i == 20 ? -32768 : 0)};
        icm_packet(&f, 0x68, a, g, 0, (uint16_t)(i * 125));
    }
    n = fc_icm42688_read_fifo(&s, out, 256);
    int order_ok = 1;
    for (int i = 0; i < n; i++) if (out[i].ts != (uint16_t)(i * 125)) order_ok = 0;
    CHECK(n == 100 && order_ok && s.clipped == 2 && f.len == 0);

    /* `max` respected, rest stays queued */
    for (int i = 0; i < 10; i++) icm_packet(&f, 0x68, a1, g1, 0, 0);
    CHECK(fc_icm42688_read_fifo(&s, out, 4) == 4 && f.len == 6 * 16);
    CHECK(fc_icm42688_read_fifo(&s, out, 256) == 6);

    /* garbage header mid-stream: keep the good ones, flush, resync */
    icm_packet(&f, 0x68, a1, g1, 0, 0);
    icm_packet(&f, 0x13, a1, g1, 0, 0);
    icm_packet(&f, 0x68, a1, g1, 0, 0);
    n = fc_icm42688_read_fifo(&s, out, 256);
    CHECK(n == 1 && s.bad_headers == 1 && f.len == 0);

    /* overflow: count at FIFO size -> flush, nothing returned */
    for (int i = 0; i < 128; i++) icm_packet(&f, 0x68, a1, g1, 0, 0);
    n = fc_icm42688_read_fifo(&s, out, 256);
    CHECK(n == 0 && s.overflows == 1 && f.len == 0);
    CHECK(fc_icm42688_read_fifo(&s, out, 256) == 0);

    printf("icm42688 : init/config readback, rotation, 100-sample burst in order, clip count %u, "
           "bad header and overflow resync\n", s.clipped);
}

/* ---------------- fake MS5611 ---------------- */
typedef struct {
    uint16_t prom[8];
    uint32_t d1, d2, t_conv;
    int      conv;               /* 0 none, 1 pressure, 2 temperature */
    unsigned resets, conv_d1, conv_d2;
} fake_ms;

static int ms_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    fake_ms *f = ctx;
    uint8_t c = tx[0];
    if (c == 0x1E) { f->resets++; f->conv = 0; return 0; }
    if (c >= 0xA0 && c <= 0xAE && len >= 3) {
        uint16_t w = f->prom[(c - 0xA0) / 2];
        rx[1] = (uint8_t)(w >> 8); rx[2] = (uint8_t)w;
        return 0;
    }
    if (c >= 0x40 && c <= 0x48) { f->conv = 1; f->t_conv = now_us; f->conv_d1++; return 0; }
    if (c >= 0x50 && c <= 0x58) { f->conv = 2; f->t_conv = now_us; f->conv_d2++; return 0; }
    if (c == 0x00 && len >= 4) {
        uint32_t v = 0;
        if (f->conv && now_us - f->t_conv >= 8220) v = f->conv == 1 ? f->d1 : f->d2;
        f->conv = 0;
        rx[1] = (uint8_t)(v >> 16); rx[2] = (uint8_t)(v >> 8); rx[3] = (uint8_t)v;
    }
    return 0;
}

/* independent floating-point version of the datasheet formulas */
static void ref_comp(const uint16_t C[8], double D1, double D2, double *T, double *P)
{
    double dT = D2 - C[5] * 256.0, TEMP = 2000 + dT * C[6] / 8388608.0;
    double OFF = C[2] * 65536.0 + C[4] * dT / 128.0, SENS = C[1] * 32768.0 + C[3] * dT / 256.0;
    if (TEMP < 2000) {
        double T2 = dT * dT / 2147483648.0, OFF2 = 5 * (TEMP - 2000) * (TEMP - 2000) / 2;
        double SENS2 = 5 * (TEMP - 2000) * (TEMP - 2000) / 4;
        if (TEMP < -1500) { OFF2 += 7 * (TEMP + 1500) * (TEMP + 1500); SENS2 += 11 * (TEMP + 1500) * (TEMP + 1500) / 2; }
        TEMP -= T2; OFF -= OFF2; SENS -= SENS2;
    }
    *T = TEMP; *P = (D1 * SENS / 2097152.0 - OFF) / 32768.0;
}

static void test_ms5611(void)
{
    static fake_ms f;
    const uint16_t C[8] = {0x0123, 40127, 36924, 23317, 23282, 33464, 28312, 0x5A50};
    memcpy(f.prom, C, sizeof C);
    f.prom[7] = (uint16_t)((f.prom[7] & 0xFFF0) | fc_ms5611_crc4(f.prom));
    f.d1 = 9085466; f.d2 = 8569150;
    fc_spi_dev dev = {&f, ms_xfer, fake_delay, fake_time};
    fc_ms5611 s;

    /* datasheet example */
    int32_t T, P;
    fc_ms5611_compensate(C, 9085466, 8569150, &T, &P);
    CHECK(T == 2007 && P == 100009);

    CHECK(fc_ms5611_init(&s, &dev) == 0 && f.resets == 1);
    int got = 0;
    for (int i = 0; i < 2000; i++) {            /* 2 s at 1 kHz polling */
        if (fc_ms5611_update(&s)) got++;
        now_us += 1000;
    }
    CHECK(s.p_pa == 100009 && s.temp_c100 == 2007 && s.errors == 0);
    CHECK(got > 150 && got < 200);              /* ~9.1 ms per conversion, 1 in 6 is temperature */
    CHECK(f.conv_d2 * 4 < f.conv_d1 && f.conv_d2 * 7 > f.conv_d1);
    float t_ok = s.temp_c; int p_ok = (int)s.p_pa;

    /* bad CRC / dead bus refused */
    fake_ms g = f;
    g.prom[3] ^= 0x0100;
    fc_spi_dev dg = {&g, ms_xfer, fake_delay, fake_time};
    CHECK(fc_ms5611_init(&s, &dg) == -1);
    memset(g.prom, 0, sizeof g.prom);
    CHECK(fc_ms5611_init(&s, &dg) == -1);

    /* second-order compensation (cold) against the independent version */
    double rt, rp;
    uint32_t cold[3] = {8569150 - 200000, 8569150 - 600000, 8569150 - 1200000};
    int so_ok = 1;
    for (int i = 0; i < 3; i++) {
        fc_ms5611_compensate(C, 9085466, cold[i], &T, &P);
        ref_comp(C, 9085466, cold[i], &rt, &rp);
        if (!NEAR(T, rt, 1.0) || !NEAR(P, rp, 2.0)) so_ok = 0;
    }
    fc_ms5611_compensate(C, 9085466, cold[2], &T, &P);
    CHECK(so_ok && T < -1500);

    CHECK(NEAR(fc_baro_altitude(101325.0f, 101325.0f), 0.0, 0.01));
    CHECK(NEAR(fc_baro_altitude(89874.6f, 101325.0f), 1000.0, 0.5));     /* ISA table */
    printf("ms5611   : datasheet example T=%.2f C P=%d Pa, %d samples in 2 s, CRC4 rejects, "
           "2nd order to %.1f C, ISA 1000 m ok\n", (double)t_ok, p_ok, got, T / 100.0);
}

/* ---------------- UBX ---------------- */
static void put32(uint8_t *b, int32_t v) { for (int i = 0; i < 4; i++) b[i] = (uint8_t)((uint32_t)v >> (8*i)); }

static int feed(fc_ubx_parser *p, const uint8_t *b, int n, int *msgs)
{
    int last = 0;
    for (int i = 0; i < n; i++) if (fc_ubx_parse(p, b[i])) { (*msgs)++; last = 1; }
    return last;
}

static void test_ubx(void)
{
    uint8_t pvt[92] = {0}, frame[200], rel[64] = {0}, rframe[100];
    put32(pvt + 0, 345600000);
    pvt[20] = 3; pvt[21] = 0x01 | 0x02 | (2 << 6); pvt[23] = 28;
    put32(pvt + 24, 904125123);      /* lon 90.4125123 */
    put32(pvt + 28, 238103456);      /* lat 23.8103456 */
    put32(pvt + 32, 12345); put32(pvt + 36, 10000);
    put32(pvt + 40, 14); put32(pvt + 44, 21);
    put32(pvt + 48, 1500); put32(pvt + 52, -2500); put32(pvt + 56, 300);
    put32(pvt + 68, 40);
    pvt[76] = 120;                   /* pDOP 1.2 */
    int fl = fc_ubx_frame(FC_UBX_NAV, FC_UBX_NAV_PVT, pvt, 92, frame, sizeof frame);
    CHECK(fl == 100);

    rel[0] = 1;
    put32(rel + 4, 345600000);
    put32(rel + 8, 57); put32(rel + 12, 82); put32(rel + 16, -1);
    put32(rel + 20, 100); rel[35] = 5;           /* 1.0005 m */
    put32(rel + 24, 25500000);                   /* 255 deg -> -105 deg */
    put32(rel + 52, 50000);                      /* 0.5 deg */
    put32(rel + 60, 0x01 | 0x02 | 0x04 | (2 << 3) | 0x100);
    int rl = fc_ubx_frame(FC_UBX_NAV, FC_UBX_NAV_RELPOSNED, rel, 64, rframe, sizeof rframe);

    static fc_ubx_parser p;
    fc_ubx_init(&p);
    int msgs = 0;
    const uint8_t junk[] = {0x00, 0xB5, 0x13, 0xB5, 0xB5, 0x62, 0x01, 0x07, 0xFF, 0xFF, 0x55};
    feed(&p, junk, sizeof junk, &msgs);                  /* false sync with absurd length */
    CHECK(msgs == 0 && p.too_long == 1);

    /* split across calls: byte by byte is what the UART ISR does anyway; also chunks */
    feed(&p, frame, 37, &msgs);
    CHECK(feed(&p, frame + 37, fl - 37, &msgs) == 1 && msgs == 1);
    fc_ubx_pvt o;
    CHECK(fc_ubx_decode_pvt(&p, &o));
    CHECK(o.fix_type == 3 && o.fix_ok && o.diff && o.carr == 2 && o.num_sv == 28);
    CHECK(NEAR(o.lat_deg, 23.8103456, 1e-9) && NEAR(o.lon_deg, 90.4125123, 1e-9));
    CHECK(NEAR(o.h_ell, 12.345, 1e-4) && NEAR(o.h_msl, 10.0, 1e-4));
    CHECK(NEAR(o.vel_n, 1.5, 1e-5) && NEAR(o.vel_e, -2.5, 1e-5) && NEAR(o.vel_d, 0.3, 1e-5));
    CHECK(NEAR(o.h_acc, 0.014, 1e-6) && NEAR(o.s_acc, 0.04, 1e-6) && NEAR(o.pdop, 1.2, 1e-5));
    fc_ubx_relpos r;
    CHECK(!fc_ubx_decode_relpos(&p, &r));                /* wrong message type */

    /* one bit flipped in the payload -> dropped; the next frame still gets through */
    uint8_t bad[200];
    memcpy(bad, frame, (size_t)fl); bad[40] ^= 0x04;
    feed(&p, bad, fl, &msgs);
    CHECK(msgs == 1 && p.bad_ck == 1);
    CHECK(feed(&p, rframe, rl, &msgs) == 1 && msgs == 2);
    CHECK(fc_ubx_decode_relpos(&p, &r));
    CHECK(NEAR(r.n, 0.57, 1e-6) && NEAR(r.e, 0.82, 1e-6) && NEAR(r.length, 1.0005, 1e-6));
    CHECK(NEAR(r.heading, -105.0 * 0.0174532925, 1e-6) && NEAR(r.acc_heading, 0.5 * 0.0174532925, 1e-7));
    CHECK(r.fix_ok && r.diff && r.rel_valid && r.carr == 2 && r.heading_valid && !r.moving);

    /* two frames back to back, then trailing garbage */
    uint8_t two[300];
    memcpy(two, rframe, (size_t)rl); memcpy(two + rl, frame, (size_t)fl);
    feed(&p, two, rl + fl, &msgs);
    CHECK(msgs == 4 && fc_ubx_decode_pvt(&p, &o));

    /* CFG-VALSET: measurement rate 100 ms, NAV-PVT every epoch on UART1 */
    fc_ubx_valset v;
    fc_ubx_valset_begin(&v, FC_UBX_LAYER_RAM | FC_UBX_LAYER_BBR);
    CHECK(fc_ubx_valset_add(&v, FC_UBX_KEY_RATE_MEAS, 100) == 0);
    CHECK(fc_ubx_valset_add(&v, FC_UBX_KEY_MSGOUT_NAV_PVT_UART1, 1) == 0);
    CHECK(fc_ubx_valset_add(&v, 0x70000000u, 1) == -1);  /* bad size code */
    uint8_t vf[64];
    int vl = fc_ubx_valset_frame(&v, vf, sizeof vf);
    CHECK(vl == 4 + 6 + 5 + 8 && vf[2] == 0x06 && vf[3] == 0x8A && vf[4] == 15);
    CHECK(vf[7] == 3 && vf[10] == 0x01 && vf[13] == 0x30 && vf[14] == 100 && vf[15] == 0);
    CHECK(feed(&p, vf, vl, &msgs) == 1 && p.cls == 0x06 && p.len == 15);
    printf("ubx      : NAV-PVT (RTK fixed, 28 SV) and RELPOSNED (heading -105.0 deg, 1.0005 m) decoded; "
           "garbage, bit error, split and back-to-back frames; CFG-VALSET built\n");
}

/* ---------------- DShot ---------------- */
static void test_dshot(void)
{
    /* 1046, no telemetry: 12-bit 0x82C, nibbles 8^2^C = 6 -> 0x82C6; bidirectional CRC ~6 = 9 */
    CHECK(fc_dshot_packet(1046, 0, 0) == 0x82C6);
    CHECK(fc_dshot_packet(1046, 0, 1) == 0x82C9);
    int ok = 1;
    for (int v = 0; v < 2048; v++) for (int t = 0; t < 2; t++) for (int b = 0; b < 2; b++) {
        uint16_t val; int tel;
        uint16_t pk = fc_dshot_packet((uint16_t)v, t, b);
        if (!fc_dshot_unpack(pk, b, &val, &tel) || val != v || tel != t) ok = 0;
        if (fc_dshot_unpack(pk ^ 0x0100, b, &val, &tel)) ok = 0;    /* single bit error caught */
    }
    CHECK(ok);
    CHECK(fc_dshot_value(0, 0.7f) == 0 && fc_dshot_value(1, 0.0f) == 48 && fc_dshot_value(1, 1.0f) == 2047);

    uint32_t arr, buf[FC_DSHOT_DMA_LEN];
    CHECK(fc_dshot_dma(0x82C6, 240000000u, 600, &arr, buf) == FC_DSHOT_DMA_LEN);
    CHECK(arr == 399 && buf[0] == 300 && buf[1] == 150 && buf[16] == 0 && buf[17] == 0);
    uint16_t rebuilt = 0;
    for (int i = 0; i < 16; i++) rebuilt = (uint16_t)(rebuilt << 1 | (buf[i] == 300));
    CHECK(rebuilt == 0x82C6);
    CHECK(fc_dshot_dma(0x82C6, 240000000u, 150, &arr, buf) > 0 && arr == 1599);
    CHECK(fc_dshot_dma(0x82C6, 1000000u, 600, &arr, buf) == -1);      /* clock too slow */

    /* eRPM reply roundtrip: the 9-bit mantissa loses at most 1/256 of the period */
    ok = 1;
    for (uint32_t per = 20; per < 60000; per = per * 11 / 10 + 1) {
        uint32_t got;
        if (!fc_dshot_decode_reply(fc_dshot_encode_reply(per), &got)) ok = 0;
        if (fabs((double)got - per) > per / 256.0 + 1) ok = 0;
    }
    CHECK(ok);
    uint32_t got = 1;
    CHECK(fc_dshot_decode_reply(fc_dshot_encode_reply(0), &got) && got == 0);    /* stopped */
    uint32_t raw = fc_dshot_encode_reply(500);
    int caught = 0;
    for (int b = 0; b < 21; b++) if (!fc_dshot_decode_reply(raw ^ (1u << b), &got)) caught++;
    CHECK(caught >= 19);
    /* 14-pole motor, 500 us electrical period -> 2000 eHz / 7 = 285.7 rotor Hz */
    CHECK(NEAR(fc_dshot_rotor_hz(500, 14), 285.714, 0.01));
    printf("dshot    : 1046 -> 0x82C6 (bidir 0x82C9), all 8192 frames roundtrip, DShot600 @240 MHz "
           "ARR 399 / 300 / 150, eRPM reply roundtrip, %d/21 bit errors caught\n", caught);
}

/* ---------------- TF rangefinder ---------------- */
static int tf_frame(uint8_t *b, uint16_t cm, uint16_t str)
{
    b[0] = 0x59; b[1] = 0x59; b[2] = (uint8_t)cm; b[3] = (uint8_t)(cm >> 8);
    b[4] = (uint8_t)str; b[5] = (uint8_t)(str >> 8); b[6] = 0x00; b[7] = 0x09;   /* 2304/8-256 = 32 C */
    uint8_t s = 0; for (int i = 0; i < 8; i++) s = (uint8_t)(s + b[i]);
    b[8] = s;
    return 9;
}

static void test_range(void)
{
    fc_range_tf p;
    fc_range_tf_init(&p, 0.1f, 12.0f);
    uint8_t s[64]; int n = 0;
    s[n++] = 0x12; s[n++] = 0x59; s[n++] = 0x00;                 /* garbage incl. a lone 0x59 */
    n += tf_frame(s + n, 350, 800);
    n += tf_frame(s + n, 351, 50);                               /* weak */
    n += tf_frame(s + n, 1500, 800);                             /* beyond 12 m */
    int bad_at = n; n += tf_frame(s + n, 352, 800); s[bad_at + 4] ^= 0x10;   /* corrupted */
    n += tf_frame(s + n, 353, 800);
    fc_range_sample out[8]; int k = 0;
    for (int i = 0; i < n; i++) if (fc_range_tf_parse(&p, s[i], (uint32_t)i, &out[k])) k++;
    CHECK(k == 4 && p.bad_ck == 1);
    CHECK(out[0].valid && NEAR(out[0].m, 3.50, 1e-5) && NEAR(p.temp_c, 32.0, 1e-4));
    CHECK(!out[1].valid && !out[2].valid);
    CHECK(out[3].valid && NEAR(out[3].m, 3.53, 1e-5));
    printf("range    : TF frames: valid 3.50 m, weak and out-of-range flagged, checksum error dropped\n");
}

/* ---------------- geo ---------------- */
static void test_geo(void)
{
    fc_geo_origin o;
    float n, e, d;
    /* reference arc lengths of 0.01 deg from the WGS-84 meridian / prime-vertical radii */
    fc_geo_init(&o, 0.0, 0.0, 0.0);
    fc_geo_to_ned(&o, 0.01, 0.0, 0.0, &n, &e, &d);
    CHECK(NEAR(n, 1105.7428, 0.01) && NEAR(e, 0.0, 1e-4) && NEAR(d, 0.0, 1e-6));
    fc_geo_to_ned(&o, 0.0, 0.01, 0.0, &n, &e, &d);
    CHECK(NEAR(e, 1113.1949, 0.01) && NEAR(n, 0.0, 1e-4));
    fc_geo_init(&o, 45.0, 10.0, 0.0);
    fc_geo_to_ned(&o, 45.0, 10.01, 0.0, &n, &e, &d);
    /* along a parallel: 788.468 m, and the parallel curves poleward of the tangent plane */
    CHECK(NEAR(sqrt((double)n*n + (double)e*e), 788.4684, 0.01) && NEAR(n, 788.4684*788.4684/(2*6388838.29), 0.002));

    /* roundtrip over a 2 km field near Dhaka, 0..120 m height */
    fc_geo_init(&o, 23.8103, 90.4125, 8.0);
    double worst = 0;
    for (int i = -10; i <= 10; i++) for (int j = -10; j <= 10; j++) {
        float nn = 100.0f * (float)i, ee = 100.0f * (float)j, dd = -6.0f * (float)(i + 10);
        double la, lo, h;
        fc_geo_from_ned(&o, nn, ee, dd, &la, &lo, &h);
        fc_geo_to_ned(&o, la, lo, h, &n, &e, &d);
        double err = sqrt((double)(n-nn)*(n-nn) + (double)(e-ee)*(e-ee) + (double)(d-dd)*(d-dd));
        if (err > worst) worst = err;
    }
    CHECK(worst < 0.002);     /* float storage of 1000 m: ~0.06 mm; the rest is the inverse */
    printf("geo      : 0.01 deg lat/lon at equator and 45 N match WGS-84 to 1 cm, "
           "2 km roundtrip worst %.2f mm\n", worst * 1000.0);
}

int main(void)
{
    test_icm();
    test_ms5611();
    test_ubx();
    test_dshot();
    test_range();
    test_geo();
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
