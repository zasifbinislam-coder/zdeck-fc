#include "fc_fm25.h"

#define CHUNK 128     /* bytes per SPI transfer (FC_BUS_MAX limits a single read) */

int fc_fm25_init(fc_fm25 *f, const fc_spi_dev *dev, uint32_t size)
{
    f->dev = dev; f->size = size;
    uint8_t id[9];
    if (fc_spi_cmd_read(dev, 0x9F, id, 9)) return -1;
    /* Cypress parts answer 6 x 0x7F continuation, then 0xC2 (manufacturer) */
    for (int i = 0; i < 9; i++) if (id[i] == 0xC2) return 0;
    return -1;
}

int fc_fm25_read(const fc_fm25 *f, uint32_t addr, uint8_t *out, unsigned n)
{
    if (addr + n > f->size) return -1;
    while (n) {
        unsigned k = n > CHUNK ? CHUNK : n;
        uint8_t tx[3 + CHUNK] = {0x03, (uint8_t)(addr >> 8), (uint8_t)addr}, rx[3 + CHUNK];
        if (f->dev->xfer(f->dev->ctx, tx, rx, 3 + k)) return -1;
        for (unsigned i = 0; i < k; i++) out[i] = rx[3 + i];
        out += k; addr += k; n -= k;
    }
    return 0;
}

int fc_fm25_write(const fc_fm25 *f, uint32_t addr, const uint8_t *in, unsigned n)
{
    if (addr + n > f->size) return -1;
    while (n) {
        unsigned k = n > CHUNK ? CHUNK : n;
        uint8_t tx[3 + CHUNK] = {0x02, (uint8_t)(addr >> 8), (uint8_t)addr};
        for (unsigned i = 0; i < k; i++) tx[3 + i] = in[i];
        if (fc_spi_cmd(f->dev, 0x06)) return -1;         /* write enable, cleared after each write */
        if (f->dev->xfer(f->dev->ctx, tx, 0, 3 + k)) return -1;
        in += k; addr += k; n -= k;
    }
    return 0;
}
