#ifndef FC_ICM42688_H
#define FC_ICM42688_H

#include "fc_bus.h"
#include "../core/fc_core.h"

/* TDK ICM-42688-P on SPI. Gyro +-2000 dps, accel +-16 g, both at 8 kHz (or 2 kHz), streamed
 * through the FIFO as packet 3 (16 B: header, accel, gyro, temp, timestamp). The loop drains
 * the FIFO in bursts and gets every sample: the 2 kHz front end and the RPM notch need them all. */

#define FC_ICM_WHO_AM_I_VAL 0x47
#define FC_ICM_FIFO_BYTES   2048   /* FIFO size; count at or above this = overflowed. VERIFY vs datasheet */
#define FC_ICM_PKT          16

typedef struct {
    fc_vec3  gyro;      /* rad/s, board frame */
    fc_vec3  accel;     /* m/s^2, board frame */
    float    temp_c;
    uint16_t ts;        /* sensor ODR timestamp, 1 us/LSB at default TMST_RES, wraps. VERIFY */
    uint8_t  clipped;   /* some axis at full scale */
} fc_icm_sample;

typedef struct {
    const fc_spi_dev *dev;
    int      odr_hz;
    float    rot[3][3];             /* sensor -> board (mounting) */
    float    gyro_scale, accel_scale;
    unsigned samples, clipped, bad_headers, overflows, fifo_resets;
} fc_icm42688;

/* odr_hz: 8000 or 2000. Returns 0 on success, -1 no/wrong device, -2 bus error,
 * -3 configuration did not read back. */
int  fc_icm42688_init(fc_icm42688 *s, const fc_spi_dev *dev, int odr_hz);
void fc_icm42688_set_rotation(fc_icm42688 *s, const float r[3][3]);
/* Drain up to `max` samples. Returns samples read (0 if none), -1 on bus error.
 * Overflow or a bad packet header flushes the FIFO (the stream is resynchronised; samples lost). */
int  fc_icm42688_read_fifo(fc_icm42688 *s, fc_icm_sample *out, int max);
void fc_icm42688_flush(fc_icm42688 *s);

#endif
