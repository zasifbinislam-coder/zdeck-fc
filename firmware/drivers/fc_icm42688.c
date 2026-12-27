#include "fc_icm42688.h"

/* bank 0 registers */
#define R_DEVICE_CONFIG      0x11   /* bit0 SOFT_RESET_CONFIG */
#define R_FIFO_CONFIG        0x16   /* [7:6] FIFO_MODE: 00 bypass, 01 stream, 10 stop-on-full */
#define R_FIFO_COUNTH        0x2E   /* + 0x2F, big endian, bytes (INTF_CONFIG0 default) */
#define R_FIFO_DATA          0x30
#define R_SIGNAL_PATH_RESET  0x4B   /* bit1 FIFO_FLUSH. VERIFY vs datasheet */
#define R_INTF_CONFIG0       0x4C
#define R_PWR_MGMT0          0x4E   /* [3:2] ACCEL_MODE, [1:0] GYRO_MODE; 11 = low noise */
#define R_GYRO_CONFIG0       0x4F   /* [7:5] FS_SEL (000 = 2000 dps), [3:0] ODR */
#define R_ACCEL_CONFIG0      0x50   /* [7:5] FS_SEL (000 = 16 g),     [3:0] ODR */
#define R_FIFO_CONFIG1       0x5F   /* bit0 ACCEL_EN, bit1 GYRO_EN, bit2 TEMP_EN. VERIFY */
#define R_WHO_AM_I           0x75
#define R_REG_BANK_SEL       0x76

/* FIFO_COUNT big endian + sensor data big endian (defaults) + I2C interface off (SPI only).
 * Bit layout [5] FIFO_COUNT_ENDIAN [4] SENSOR_DATA_ENDIAN [1:0] UI_SIFS_CFG=11. VERIFY */
#define INTF_CONFIG0_VAL     0x33
#define PWR_LN               0x0F
#define FIFO_STREAM          0x40
#define FIFO_PKT3            0x07
#define ODR_8K               0x03
#define ODR_2K               0x05

/* FIFO header: bit7 empty, bit6 has accel, bit5 has gyro, bit4 20-bit, [3:2] timestamp */
#define HDR_EMPTY            0x80
#define HDR_ACC_GYRO         0x60
#define HDR_20BIT            0x10

#define D2R 0.01745329252f
#define G   9.80665f

static int16_t be16(const uint8_t *p) { return (int16_t)(uint16_t)((unsigned)p[0] << 8 | p[1]); }

void fc_icm42688_flush(fc_icm42688 *s)
{
    fc_spi_write_reg(s->dev, R_SIGNAL_PATH_RESET, 0x02);
    s->fifo_resets++;
}

void fc_icm42688_set_rotation(fc_icm42688 *s, const float r[3][3])
{
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) s->rot[i][j] = r[i][j];
}

static int write_check(const fc_spi_dev *d, uint8_t reg, uint8_t v)
{
    uint8_t b = 0;
    if (fc_spi_write_reg(d, reg, v) || fc_spi_read_reg(d, reg, &b)) return -2;
    return b == v ? 0 : -3;
}

int fc_icm42688_init(fc_icm42688 *s, const fc_spi_dev *dev, int odr_hz)
{
    memset(s, 0, sizeof *s);
    s->dev = dev;
    s->odr_hz = odr_hz == 2000 ? 2000 : 8000;
    for (int i = 0; i < 3; i++) s->rot[i][i] = 1.0f;
    s->gyro_scale  = D2R / 16.4f;          /* 16.4 LSB/(deg/s) at +-2000 dps */
    s->accel_scale = G / 2048.0f;          /* 2048 LSB/g at +-16 g */

    uint8_t who = 0;
    if (fc_spi_write_reg(dev, R_REG_BANK_SEL, 0)) return -2;
    if (fc_spi_read_reg(dev, R_WHO_AM_I, &who)) return -2;
    if (who != FC_ICM_WHO_AM_I_VAL) return -1;

    if (fc_spi_write_reg(dev, R_DEVICE_CONFIG, 0x01)) return -2;
    fc_bus_delay(dev, 1000);               /* 1 ms after soft reset */
    if (fc_spi_read_reg(dev, R_WHO_AM_I, &who) || who != FC_ICM_WHO_AM_I_VAL) return -1;

    uint8_t odr = s->odr_hz == 2000 ? ODR_2K : ODR_8K;
    int r;
    if ((r = write_check(dev, R_INTF_CONFIG0, INTF_CONFIG0_VAL))) return r;
    if ((r = write_check(dev, R_GYRO_CONFIG0, odr))) return r;          /* FS 000 = 2000 dps */
    if ((r = write_check(dev, R_ACCEL_CONFIG0, odr))) return r;         /* FS 000 = 16 g */
    if ((r = write_check(dev, R_FIFO_CONFIG1, FIFO_PKT3))) return r;
    if ((r = write_check(dev, R_FIFO_CONFIG, FIFO_STREAM))) return r;
    if (fc_spi_write_reg(dev, R_PWR_MGMT0, PWR_LN)) return -2;
    fc_bus_delay(dev, 300);                /* no register writes for 200 us after mode change */
    uint8_t pm = 0;
    if (fc_spi_read_reg(dev, R_PWR_MGMT0, &pm)) return -2;
    if (pm != PWR_LN) return -3;
    fc_bus_delay(dev, 50000);              /* gyro start-up ~45 ms */
    fc_icm42688_flush(s);
    s->fifo_resets = 0;
    return 0;
}

static fc_vec3 rotate(const float r[3][3], float x, float y, float z)
{
    fc_vec3 o = { r[0][0]*x + r[0][1]*y + r[0][2]*z,
                  r[1][0]*x + r[1][1]*y + r[1][2]*z,
                  r[2][0]*x + r[2][1]*y + r[2][2]*z };
    return o;
}

/* full scale (or the -32768 "invalid" code, treated the same: do not trust that sample's axis) */
static int at_limit(int16_t v) { return v >= 32767 || v <= -32767; }

#define CHUNK (FC_BUS_MAX / FC_ICM_PKT)

int fc_icm42688_read_fifo(fc_icm42688 *s, fc_icm_sample *out, int max)
{
    uint8_t c[2], buf[CHUNK * FC_ICM_PKT];
    if (fc_spi_read_regs(s->dev, R_FIFO_COUNTH, c, 2)) return -1;
    unsigned count = (unsigned)c[0] << 8 | c[1];
    if (count >= FC_ICM_FIFO_BYTES) {      /* full: samples were lost, the packet boundary may be too */
        s->overflows++;
        fc_icm42688_flush(s);
        return 0;
    }
    int n = (int)(count / FC_ICM_PKT), got = 0;
    if (n > max) n = max;

    while (got < n) {
        int k = n - got < CHUNK ? n - got : CHUNK;
        if (fc_spi_read_regs(s->dev, R_FIFO_DATA, buf, (unsigned)k * FC_ICM_PKT)) return got ? got : -1;
        for (int j = 0; j < k; j++) {
            const uint8_t *p = buf + FC_ICM_PKT * j;
            if (p[0] & HDR_EMPTY) return got;
            if ((p[0] & (HDR_ACC_GYRO | HDR_20BIT)) != HDR_ACC_GYRO) {
                /* not a packet-3 header: we are out of step with the stream */
                s->bad_headers++;
                fc_icm42688_flush(s);
                return got;
            }
            int16_t ax = be16(p + 1), ay = be16(p + 3), az = be16(p + 5);
            int16_t gx = be16(p + 7), gy = be16(p + 9), gz = be16(p + 11);
            fc_icm_sample *o = &out[got++];
            o->accel = rotate(s->rot, ax * s->accel_scale, ay * s->accel_scale, az * s->accel_scale);
            o->gyro  = rotate(s->rot, gx * s->gyro_scale,  gy * s->gyro_scale,  gz * s->gyro_scale);
            o->temp_c = (float)(int8_t)p[13] / 2.07f + 25.0f;
            o->ts = (uint16_t)((unsigned)p[14] << 8 | p[15]);
            o->clipped = (uint8_t)(at_limit(ax) || at_limit(ay) || at_limit(az) ||
                                   at_limit(gx) || at_limit(gy) || at_limit(gz));
            s->samples++;
            if (o->clipped) s->clipped++;
        }
    }
    return got;
}
