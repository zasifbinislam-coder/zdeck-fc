#ifndef FC_FM25_H
#define FC_FM25_H

#include "fc_bus.h"

/* Cypress/Infineon FM25V02 (32 kB) and similar SPI F-RAM: no write delay, no wear.
 * WREN 0x06, WRITE 0x02 + 16-bit address, READ 0x03 + 16-bit address, RDID 0x9F. */
typedef struct { const fc_spi_dev *dev; uint32_t size; } fc_fm25;

int fc_fm25_init(fc_fm25 *f, const fc_spi_dev *dev, uint32_t size);   /* 0 ok, -1 no device */
int fc_fm25_read(const fc_fm25 *f, uint32_t addr, uint8_t *out, unsigned n);
int fc_fm25_write(const fc_fm25 *f, uint32_t addr, const uint8_t *in, unsigned n);

#endif
