#include "fc_ms5611.h"
#include <math.h>

#define CMD_RESET   0x1E
#define CMD_D1_4096 0x48
#define CMD_D2_4096 0x58
#define CMD_ADC     0x00
#define CMD_PROM    0xA0   /* + 2*i, i = 0..7 */

uint8_t fc_ms5611_crc4(const uint16_t prom[8])
{
    uint16_t w[8], rem = 0;
    for (int i = 0; i < 8; i++) w[i] = prom[i];
    w[7] &= 0xFF00;                       /* CRC nibble (and the rest of the low byte) not included */
    for (int cnt = 0; cnt < 16; cnt++) {
        rem ^= (cnt & 1) ? (uint16_t)(w[cnt >> 1] & 0x00FF) : (uint16_t)(w[cnt >> 1] >> 8);
        for (int b = 8; b > 0; b--)
            rem = (rem & 0x8000) ? (uint16_t)((rem << 1) ^ 0x3000) : (uint16_t)(rem << 1);
    }
    return (uint8_t)((rem >> 12) & 0x0F);
}

void fc_ms5611_compensate(const uint16_t C[8], uint32_t D1, uint32_t D2, int32_t *temp, int32_t *p)
{
    int64_t dT   = (int64_t)D2 - ((int64_t)C[5] << 8);
    int64_t TEMP = 2000 + (dT * C[6]) / (1 << 23);
    int64_t OFF  = ((int64_t)C[2] << 16) + ((int64_t)C[4] * dT) / (1 << 7);
    int64_t SENS = ((int64_t)C[1] << 15) + ((int64_t)C[3] * dT) / (1 << 8);

    if (TEMP < 2000) {                    /* second order, datasheet figure "low temperature" */
        int64_t T2 = (dT * dT) >> 31;
        int64_t d = TEMP - 2000, OFF2 = 5 * d * d / 2, SENS2 = 5 * d * d / 4;
        if (TEMP < -1500) {
            int64_t e = TEMP + 1500;
            OFF2 += 7 * e * e; SENS2 += 11 * e * e / 2;
        }
        TEMP -= T2; OFF -= OFF2; SENS -= SENS2;
    }
    *temp = (int32_t)TEMP;
    *p = (int32_t)((((int64_t)D1 * SENS) / (1 << 21) - OFF) / (1 << 15));
}

float fc_baro_altitude(float p_pa, float p0_pa)
{
    return 44330.77f * (1.0f - powf(p_pa / p0_pa, 0.190263f));
}

static int read_adc(const fc_spi_dev *d, uint32_t *v)
{
    uint8_t b[3];
    if (fc_spi_cmd_read(d, CMD_ADC, b, 3)) return -1;
    *v = (uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2];
    return 0;
}

int fc_ms5611_init(fc_ms5611 *s, const fc_spi_dev *dev)
{
    memset(s, 0, sizeof *s);
    s->dev = dev; s->temp_every = 5;
    if (fc_spi_cmd(dev, CMD_RESET)) return -2;
    fc_bus_delay(dev, 3000);              /* reload of the PROM takes 2.8 ms */

    int zeros = 1, ones = 1;
    for (int i = 0; i < 8; i++) {
        uint8_t b[2];
        if (fc_spi_cmd_read(dev, (uint8_t)(CMD_PROM + 2*i), b, 2)) return -2;
        s->C[i] = (uint16_t)((unsigned)b[0] << 8 | b[1]);
        if (s->C[i] != 0x0000) zeros = 0;
        if (s->C[i] != 0xFFFF) ones = 0;
    }
    if (zeros || ones) return -1;         /* MISO stuck: nothing there */
    if (fc_ms5611_crc4(s->C) != (s->C[7] & 0x0F)) return -1;
    return 0;
}

static int start(fc_ms5611 *s, int which)
{
    s->state = which;
    s->t_start = fc_bus_time(s->dev);
    return fc_spi_cmd(s->dev, which == 1 ? CMD_D1_4096 : CMD_D2_4096);
}

int fc_ms5611_update(fc_ms5611 *s)
{
    if (s->state == 0) { start(s, s->have_d2 ? 1 : 2); return 0; }
    if ((uint32_t)(fc_bus_time(s->dev) - s->t_start) < FC_MS5611_CONV_US) return 0;

    uint32_t v = 0;
    if (read_adc(s->dev, &v) || v == 0) {  /* 0 = read before the conversion ended, or no reply */
        s->errors++;
        start(s, s->state);
        return 0;
    }
    if (s->state == 2) {
        s->D2 = v; s->have_d2 = 1; s->n_since_d2 = 0;
        start(s, 1);
        return 0;
    }
    s->D1 = v;
    fc_ms5611_compensate(s->C, s->D1, s->D2, &s->temp_c100, &s->p_pa);
    if (s->p_pa < 1000 || s->p_pa > 120000) {   /* outside the sensor's 10..1200 mbar: corrupt */
        s->errors++;
        start(s, 2);
        return 0;
    }
    s->temp_c = (float)s->temp_c100 * 0.01f;
    s->pressure_pa = (float)s->p_pa;
    s->samples++;
    start(s, ++s->n_since_d2 >= s->temp_every ? 2 : 1);
    return 1;
}
