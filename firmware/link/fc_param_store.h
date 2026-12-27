#ifndef FC_PARAM_STORE_H
#define FC_PARAM_STORE_H

#include <stdint.h>
#include "fc_param.h"

/* Parameters in non-volatile memory, by name (a firmware that reorders or adds parameters still
 * loads the old values), in two slots written alternately. Each slot:
 *   "FCP1" | seq u32 | count u16 | count x {name[16], value f32} | crc32
 * Loading takes the valid slot with the higher seq, so power lost in the middle of a save leaves
 * the previous copy. Values outside a parameter's range and unknown names are skipped. */

#define FC_PSTORE_SLOT 1536      /* bytes per slot (48 parameters max) */

typedef struct {
    int (*read)(void *ctx, uint32_t addr, uint8_t *out, unsigned n);
    int (*write)(void *ctx, uint32_t addr, const uint8_t *in, unsigned n);
    void    *ctx;
    uint32_t base;               /* slot A at base, slot B at base + FC_PSTORE_SLOT */
    uint32_t seq;                /* of the slot last loaded / written */
    int      next_slot;
} fc_pstore;

uint32_t fc_crc32(const uint8_t *p, unsigned n);
/* Build a slot image into buf (FC_PSTORE_SLOT bytes); returns its length. */
int  fc_pstore_image(const fc_params *p, uint32_t seq, uint8_t *buf);
/* Returns parameters applied, 0 if nothing valid stored (defaults stay), -1 on bus error.
 * *skipped counts names unknown or values out of range. */
int  fc_pstore_load(fc_pstore *s, fc_params *p, int *skipped);
/* Write a pre-built image (fc_pstore_image with seq = s->seq + 1) to the older slot. */
int  fc_pstore_write_image(fc_pstore *s, const uint8_t *img, int len);
int  fc_pstore_save(fc_pstore *s, const fc_params *p);

#endif
