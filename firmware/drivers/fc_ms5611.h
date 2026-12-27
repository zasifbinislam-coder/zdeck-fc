#ifndef FC_MS5611_H
#define FC_MS5611_H

#include "fc_bus.h"

/* TE MS5611-01BA03 barometer on SPI. Non-blocking: call fc_ms5611_update() from a slow task
 * (>= 100 Hz); it starts a conversion, comes back once it is done (OSR 4096, 9.04 ms max),
 * reads it and starts the next. Temperature is converted once per `temp_every` pressures. */

typedef struct {
    const fc_spi_dev *dev;
    uint16_t C[8];               /* PROM: C[1..6] calibration, C[7] low nibble = CRC4 */
    int      state;              /* 0 idle, 1 converting D1 (pressure), 2 converting D2 (temperature) */
    uint32_t t_start, D1, D2;
    int      have_d2, n_since_d2, temp_every;
    int32_t  temp_c100, p_pa;    /* last compensated result */
    float    temp_c, pressure_pa;
    unsigned samples, errors;
} fc_ms5611;

#define FC_MS5611_CONV_US 9100   /* OSR 4096: 8.22 ms typ, 9.04 ms max */

/* 0 ok, -1 PROM CRC wrong or PROM all 0/all 1 (no device), -2 bus error */
int  fc_ms5611_init(fc_ms5611 *s, const fc_spi_dev *dev);
/* Returns 1 when a new pressure is ready in s->pressure_pa / s->temp_c. */
int  fc_ms5611_update(fc_ms5611 *s);

/* AN520 CRC4 over the 8 PROM words (CRC nibble itself excluded). */
uint8_t fc_ms5611_crc4(const uint16_t prom[8]);
/* Datasheet compensation incl. second order below 20 C. temp in 0.01 C, pressure in Pa. */
void fc_ms5611_compensate(const uint16_t C[8], uint32_t D1, uint32_t D2, int32_t *temp, int32_t *p);
/* ISA pressure altitude, m, relative to reference pressure p0 (101325 for standard). */
float fc_baro_altitude(float p_pa, float p0_pa);

#endif
