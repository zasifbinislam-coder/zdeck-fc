#ifndef FC_BUS_H
#define FC_BUS_H

#include <stdint.h>
#include <string.h>

/* Bus binding. Drivers never touch hardware: the board layer (STM32 HAL / ChibiOS spiExchange
 * with DMA) fills this in, tests bind a fake device.
 * xfer: assert CS, clock `len` bytes full duplex, release CS. tx NULL = send 0x00,
 *       rx NULL = discard. Returns 0 on success. */
typedef struct {
    void     *ctx;
    int      (*xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, unsigned len);
    void     (*delay_us)(void *ctx, uint32_t us);
    uint32_t (*time_us)(void *ctx);   /* free-running, wraps; compare with (uint32_t)(a - b) */
} fc_spi_dev;

#define FC_BUS_MAX 256   /* largest single read after the command byte */

/* one command/address byte, then read n bytes in the same CS cycle */
static inline int fc_spi_cmd_read(const fc_spi_dev *d, uint8_t cmd, uint8_t *out, unsigned n)
{
    uint8_t tx[FC_BUS_MAX + 1], rx[FC_BUS_MAX + 1];
    if (n > FC_BUS_MAX) return -1;
    memset(tx, 0, n + 1);
    tx[0] = cmd;
    if (d->xfer(d->ctx, tx, rx, n + 1)) return -1;
    if (n) memcpy(out, rx + 1, n);
    return 0;
}

static inline int fc_spi_cmd(const fc_spi_dev *d, uint8_t cmd)
{
    return d->xfer(d->ctx, &cmd, 0, 1);
}

/* register convention of InvenSense/TDK and Bosch SPI parts: bit 7 = read, auto-increment */
static inline int fc_spi_read_regs(const fc_spi_dev *d, uint8_t reg, uint8_t *out, unsigned n)
{
    return fc_spi_cmd_read(d, (uint8_t)(reg | 0x80u), out, n);
}

static inline int fc_spi_read_reg(const fc_spi_dev *d, uint8_t reg, uint8_t *v)
{
    return fc_spi_read_regs(d, reg, v, 1);
}

static inline int fc_spi_write_reg(const fc_spi_dev *d, uint8_t reg, uint8_t v)
{
    uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), v};
    return d->xfer(d->ctx, tx, 0, 2);
}

static inline void fc_bus_delay(const fc_spi_dev *d, uint32_t us) { if (d->delay_us) d->delay_us(d->ctx, us); }
static inline uint32_t fc_bus_time(const fc_spi_dev *d) { return d->time_us ? d->time_us(d->ctx) : 0u; }

#endif
