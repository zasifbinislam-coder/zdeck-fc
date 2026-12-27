#include "fc_param_store.h"
#include <string.h>

uint32_t fc_crc32(const uint8_t *p, unsigned n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (unsigned i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static void put32(uint8_t *b, uint32_t v) { for (int i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (8*i)); }
static uint32_t get32(const uint8_t *b) { return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24; }

int fc_pstore_image(const fc_params *p, uint32_t seq, uint8_t *buf)
{
    int n = p->n, len = 10 + n * 20 + 4;
    if (len > FC_PSTORE_SLOT) return -1;
    memcpy(buf, "FCP1", 4); put32(buf + 4, seq);
    buf[8] = (uint8_t)n; buf[9] = (uint8_t)(n >> 8);
    for (int i = 0; i < n; i++) {
        uint8_t *e = buf + 10 + i * 20;
        memset(e, 0, 16);
        strncpy((char *)e, p->def[i].name, 16);
        float v = fc_param_get(p, i);
        memcpy(e + 16, &v, 4);
    }
    put32(buf + len - 4, fc_crc32(buf, (unsigned)(len - 4)));
    return len;
}

/* 1 = valid slot in buf */
static int slot_ok(const uint8_t *b, uint32_t *seq, int *count)
{
    if (memcmp(b, "FCP1", 4)) return 0;
    int n = b[8] | b[9] << 8, len = 10 + n * 20 + 4;
    if (len > FC_PSTORE_SLOT || fc_crc32(b, (unsigned)(len - 4)) != get32(b + len - 4)) return 0;
    *seq = get32(b + 4); *count = n;
    return 1;
}

int fc_pstore_load(fc_pstore *s, fc_params *p, int *skipped)
{
    static uint8_t a[FC_PSTORE_SLOT], b[FC_PSTORE_SLOT];
    *skipped = 0;
    if (s->read(s->ctx, s->base, a, FC_PSTORE_SLOT) || s->read(s->ctx, s->base + FC_PSTORE_SLOT, b, FC_PSTORE_SLOT)) return -1;
    uint32_t sa = 0, sb = 0; int na = 0, nb = 0;
    int va = slot_ok(a, &sa, &na), vb = slot_ok(b, &sb, &nb);
    if (!va && !vb) { s->seq = 0; s->next_slot = 0; return 0; }
    int use_b = vb && (!va || (int32_t)(sb - sa) > 0);
    const uint8_t *img = use_b ? b : a;
    int n = use_b ? nb : na;
    s->seq = use_b ? sb : sa; s->next_slot = use_b ? 0 : 1;
    int applied = 0;
    for (int i = 0; i < n; i++) {
        char name[17]; memcpy(name, img + 10 + i * 20, 16); name[16] = 0;
        float v; memcpy(&v, img + 10 + i * 20 + 16, 4);
        int k = fc_param_find(p, name);
        if (k >= 0 && fc_param_set(p, k, v)) applied++; else (*skipped)++;
    }
    return applied;
}

int fc_pstore_write_image(fc_pstore *s, const uint8_t *img, int len)
{
    if (len <= 0) return -1;
    uint32_t addr = s->base + (uint32_t)s->next_slot * FC_PSTORE_SLOT;
    if (s->write(s->ctx, addr, img, (unsigned)len)) return -1;
    s->seq = get32(img + 4); s->next_slot ^= 1;
    return 0;
}

int fc_pstore_save(fc_pstore *s, const fc_params *p)
{
    static uint8_t img[FC_PSTORE_SLOT];
    return fc_pstore_write_image(s, img, fc_pstore_image(p, s->seq + 1, img));
}
