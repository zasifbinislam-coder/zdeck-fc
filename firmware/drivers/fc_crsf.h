#ifndef FC_CRSF_H
#define FC_CRSF_H

#include <stdint.h>
#include "../core/fc_vehicle.h"

/* CRSF (Crossfire / ExpressLRS) receiver protocol: UART 420000 baud 8N1, not inverted.
 *   frame: addr(0xC8) len type payload[len-2] crc8
 *   len counts type + payload + crc; crc8 = DVB-S2 (poly 0xD5) over type + payload.
 *   0x16 RC channels: 16 x 11 bit, little-endian bit packing, 172..1811 = 988..2012 us
 *   0x14 link statistics: RSSI, link quality, SNR ...
 * An ELRS / Crossfire receiver stops sending channel frames on link loss (failsafe "no pulses"),
 * so the link counts as lost when no channel frame arrived for `timeout_us`. */

#define FC_CRSF_CH 16

typedef struct {
    uint8_t  buf[64];
    int      n;
    uint16_t ch_us[FC_CRSF_CH];      /* last channels, microseconds */
    uint32_t t_ch_us;                /* when they arrived */
    int      have_ch;
    uint8_t  lq, rssi_dbm_neg;       /* uplink link quality %, RSSI (positive = -dBm) */
    int8_t   snr;
    unsigned frames, bad_crc, bad_len;
} fc_crsf;

void    fc_crsf_init(fc_crsf *c);
/* Returns the frame type when a valid frame completes (0x16 channels, 0x14 link), else 0. */
int     fc_crsf_parse(fc_crsf *c, uint8_t b, uint32_t t_us);
uint8_t fc_crsf_crc8(const uint8_t *p, int n);
/* Build a channels frame (tests, HIL). Returns its length (26). */
int     fc_crsf_build_channels(const uint16_t ch_us[FC_CRSF_CH], uint8_t out[26]);

/* ---- sticks and switches -> fc_inputs (any receiver protocol that gives microseconds) ---- */
typedef struct {
    int     roll, pitch, throttle, yaw;   /* channel index, 0-based (default AETR: 0,1,2,3) */
    int     arm, mode, rtl, kill;         /* switches; -1 = not used */
    fc_mode mode_pos[3];                  /* mode switch low / middle / high */
    float   deadband;                     /* fraction of half travel around centre */
    uint32_t timeout_us;
} fc_rc_map;

void fc_rc_map_default(fc_rc_map *m);
/* Fills sticks, switches and rc_ok. rc_ok = channels fresh (younger than timeout). */
void fc_rc_apply(const fc_rc_map *m, const uint16_t ch_us[FC_CRSF_CH], int have, uint32_t age_us, fc_inputs *in);

#endif
