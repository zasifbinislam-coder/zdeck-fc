/* CRSF receiver protocol, stick/switch mapping, battery measurement. */
#include "../drivers/fc_crsf.h"
#include "../drivers/fc_batt.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int feed(fc_crsf *c, const uint8_t *b, int n, uint32_t t)
{
    int got = 0;
    for (int i = 0; i < n; i++) if (fc_crsf_parse(c, b[i], t) == 0x16) got++;
    return got;
}

int main(void)
{
    /* a channels frame with every channel centred (992), as commonly captured from receivers */
    static const uint8_t centre[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81,
        0x0F, 0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD};
    fc_crsf c; fc_crsf_init(&c);
    uint8_t crc = fc_crsf_crc8(centre + 2, 23);
    CHECK(crc == 0xAD);
    CHECK(feed(&c, centre, sizeof centre, 100) == 1);
    int all_mid = 1;
    for (int k = 0; k < FC_CRSF_CH; k++) all_mid &= c.ch_us[k] == 1500;
    CHECK(all_mid);

    /* build -> parse round trip over the whole range */
    uint16_t ch[FC_CRSF_CH], err = 0;
    for (int k = 0; k < FC_CRSF_CH; k++) ch[k] = (uint16_t)(988 + k * 68);
    uint8_t f[26];
    fc_crsf_build_channels(ch, f);
    fc_crsf_init(&c);
    CHECK(feed(&c, f, 26, 200) == 1);
    for (int k = 0; k < FC_CRSF_CH; k++) { int d = abs((int)c.ch_us[k] - ch[k]); if (d > err) err = (uint16_t)d; }
    CHECK(err <= 1);

    /* garbage, a bit error, a split frame, a link-statistics frame */
    fc_crsf_init(&c);
    uint8_t junk[] = {0x00, 0xC8, 0xFF, 0x13, 0xC8};
    feed(&c, junk, sizeof junk, 0);
    uint8_t bad[26]; memcpy(bad, f, 26); bad[10] ^= 0x04;
    int got_after_junk = feed(&c, f, 26, 250);            /* false start must not eat it */
    int got_bad = feed(&c, bad, 26, 0);
    int got = feed(&c, f, 13, 300) + feed(&c, f + 13, 13, 300);
    uint8_t link[14] = {0xC8, 12, 0x14, 70, 72, 98, 9, 0, 2, 3, 80, 100, 8, 0};
    link[13] = fc_crsf_crc8(link + 2, 11);
    int lt = 0; for (int i = 0; i < 14; i++) lt |= fc_crsf_parse(&c, link[i], 400) == 0x14;
    printf("crsf     : centre frame CRC 0x%02X (captured 0xAD); 16 channels round trip within %u us; "
           "garbage then a good frame (kept), bit error rejected (%u bad CRC), split frame ok; LQ %u%% RSSI -%u dBm\n",
           crc, err, c.bad_crc, c.lq, c.rssi_dbm_neg);
    CHECK(got_after_junk == 1 && got_bad == 0 && c.bad_crc >= 1 && got == 1 && lt && c.lq == 98 && c.rssi_dbm_neg == 70);

    /* mapping */
    fc_rc_map m; fc_rc_map_default(&m);
    fc_inputs in; memset(&in, 0, sizeof in);
    uint16_t s[FC_CRSF_CH];
    for (int k = 0; k < FC_CRSF_CH; k++) s[k] = 1000;
    s[0] = 2000; s[1] = 2000; s[2] = 1000; s[3] = 1505; s[4] = 2000; s[5] = 1500;
    fc_rc_apply(&m, s, 1, 10000, &in);
    CHECK(in.rc_ok && in.roll > 0.99f && in.pitch < -0.99f && in.throttle < 0.01f && in.yaw == 0.0f);
    CHECK(in.arm && !in.kill && in.mode == FC_MODE_LOITER);
    s[5] = 1000; fc_rc_apply(&m, s, 1, 0, &in); CHECK(in.mode == FC_MODE_ALTHOLD);
    s[5] = 2000; fc_rc_apply(&m, s, 1, 0, &in); CHECK(in.mode == FC_MODE_AUTO);
    s[6] = 2000; fc_rc_apply(&m, s, 1, 0, &in); CHECK(in.mode == FC_MODE_RTL);   /* RTL switch wins */
    s[7] = 2000; fc_rc_apply(&m, s, 1, 0, &in); CHECK(in.kill);
    fc_rc_apply(&m, s, 1, 600000, &in); CHECK(!in.rc_ok);                       /* stale = lost */
    fc_rc_apply(&m, s, 0, 0, &in); CHECK(!in.rc_ok);
    printf("mapping  : AETR, stick forward = pitch -%.0f, 3-position mode AltHold/Loiter/Auto, RTL and kill switches, "
           "link lost after 0.5 s without frames\n", 1.0);

    /* battery: 14S at 3.3 V full scale, 50 A full scale; 30 A for 60 s */
    fc_batt b; fc_batt_init(&b, 18.0f, 60.0f, 0.1f);
    for (int i = 0; i < 24000; i++) {
        float noise = (i % 7 - 3) * 0.01f;
        fc_batt_update(&b, 50.4f / 18.0f + noise, 0.1f + 30.0f / 60.0f, 0.0025f);
    }
    printf("battery  : 50.4 V -> %.2f V, 30 A -> %.2f A, 60 s -> %.0f mAh (500 expected)\n", b.v, b.a, b.mah);
    CHECK(fabsf(b.v - 50.4f) < 0.2f && fabsf(b.a - 30.0f) < 0.1f && fabsf(b.mah - 500.0f) < 2.0f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
