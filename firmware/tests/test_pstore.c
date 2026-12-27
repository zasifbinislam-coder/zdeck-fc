/* Parameters in FRAM: FM25 driver against a fake chip, save / load by name, two slots,
 * a corrupted slot, power lost in the middle of a save, unknown names and bad values. */
#include "../drivers/fc_fm25.h"
#include "../link/fc_param_store.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* ---- fake FM25V02: 32 kB, write-enable latch cleared by every write, optional power cut ---- */
static uint8_t mem[32768];
static int wel, cut_after = -1, writes_without_wren;
static int fake_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    (void)ctx;
    uint8_t cmd = tx ? tx[0] : 0;
    if (rx) memset(rx, 0, len);
    if (cmd == 0x06) { wel = 1; return 0; }
    if (cmd == 0x9F) { for (unsigned i = 1; i < len; i++) rx[i] = i < 7 ? 0x7F : (i == 7 ? 0xC2 : 0x22); return 0; }
    unsigned a = (unsigned)(tx[1] << 8 | tx[2]);
    if (cmd == 0x03) { for (unsigned i = 3; i < len; i++) rx[i] = mem[(a + i - 3) % sizeof mem]; return 0; }
    if (cmd == 0x02) {
        if (!wel) { writes_without_wren++; return 0; }
        wel = 0;
        for (unsigned i = 3; i < len; i++) {
            if (cut_after == 0) return 0;              /* power gone: the rest never lands */
            if (cut_after > 0) cut_after--;
            mem[(a + i - 3) % sizeof mem] = tx[i];
        }
    }
    return 0;
}
static const fc_spi_dev fake = {0, fake_xfer, 0, 0};

static fc_fm25 fram;
static int rd(void *c, uint32_t a, uint8_t *o, unsigned n) { (void)c; return fc_fm25_read(&fram, a, o, n); }
static int wr(void *c, uint32_t a, const uint8_t *i, unsigned n) { (void)c; return fc_fm25_write(&fram, a, i, n); }

int main(void)
{
    static fc_vehicle v; static fc_params p;
    fc_vehicle_init(&v); fc_params_bind(&p, &v);
    CHECK(fc_fm25_init(&fram, &fake, sizeof mem) == 0);
    fc_pstore s = {rd, wr, 0, 1024, 0, 0};
    int skipped;

    /* blank chip: nothing applied, defaults kept */
    memset(mem, 0xFF, sizeof mem);
    float rtl0 = v.rtl_alt;
    CHECK(fc_pstore_load(&s, &p, &skipped) == 0 && v.rtl_alt == rtl0);

    /* save, change, reload */
    fc_param_set(&p, fc_param_find(&p, "RTL_ALT"), 22.0f);
    fc_param_set(&p, fc_param_find(&p, "FENCE_ENABLE"), 3.0f);
    fc_param_set(&p, fc_param_find(&p, "ANGLE_MAX"), 25.0f);
    CHECK(fc_pstore_save(&s, &p) == 0 && writes_without_wren == 0);
    fc_vehicle_init(&v);                                   /* power cycle: defaults again */
    int n = fc_pstore_load(&s, &p, &skipped);
    printf("save/load : %d of %d parameters restored (RTL_ALT %.0f, FENCE_ENABLE %u, ANGLE_MAX %.1f deg)\n",
           n, p.n, v.rtl_alt, v.fence.enable, v.max_angle * 57.29578f);
    CHECK(n == p.n && skipped == 0 && v.rtl_alt == 22.0f && v.fence.enable == 3u && fabsf(v.max_angle * 57.29578f - 25.0f) < 1e-3f);

    /* second save goes to the other slot; corrupt it -> the first copy comes back */
    fc_param_set(&p, fc_param_find(&p, "RTL_ALT"), 30.0f);
    CHECK(fc_pstore_save(&s, &p) == 0 && s.seq == 2);
    mem[1024 + FC_PSTORE_SLOT + 40] ^= 0x01;
    fc_vehicle_init(&v); fc_pstore_load(&s, &p, &skipped);
    CHECK(v.rtl_alt == 22.0f && s.seq == 1);
    mem[1024 + FC_PSTORE_SLOT + 40] ^= 0x01;
    fc_vehicle_init(&v); fc_pstore_load(&s, &p, &skipped);
    CHECK(v.rtl_alt == 30.0f && s.seq == 2);

    /* power lost half way through a save -> the previous save survives */
    fc_param_set(&p, fc_param_find(&p, "RTL_ALT"), 45.0f);
    cut_after = 300;
    fc_pstore_save(&s, &p);
    cut_after = -1;
    fc_vehicle_init(&v); fc_pstore_load(&s, &p, &skipped);
    printf("power cut : save interrupted after 300 bytes -> loaded seq %u, RTL_ALT %.0f (the last complete save)\n",
           (unsigned)s.seq, v.rtl_alt);
    CHECK(v.rtl_alt == 30.0f && s.seq == 2);
    fc_param_set(&p, fc_param_find(&p, "RTL_ALT"), 45.0f);
    CHECK(fc_pstore_save(&s, &p) == 0);                    /* and the next save works normally */
    fc_vehicle_init(&v); fc_pstore_load(&s, &p, &skipped);
    CHECK(v.rtl_alt == 45.0f);

    /* an older firmware's image: a parameter that no longer exists, a value now out of range */
    static uint8_t img[FC_PSTORE_SLOT];
    int len = fc_pstore_image(&p, s.seq + 1, img);
    memcpy(img + 10, "OLD_PARAM\0\0\0\0\0\0\0", 16);       /* entry 0 renamed */
    int k = fc_param_find(&p, "RTL_ALT"); float bad = 500.0f;
    memcpy(img + 10 + k * 20 + 16, &bad, 4);
    uint32_t crc = fc_crc32(img, (unsigned)(len - 4));
    for (int i = 0; i < 4; i++) img[len - 4 + i] = (uint8_t)(crc >> (8*i));
    CHECK(fc_pstore_write_image(&s, img, len) == 0);
    fc_vehicle_init(&v);
    n = fc_pstore_load(&s, &p, &skipped);
    printf("old image : %d applied, %d skipped (unknown name, RTL_ALT 500 out of range -> default %.0f kept)\n",
           n, skipped, v.rtl_alt);
    CHECK(skipped == 2 && n == p.n - 2 && v.rtl_alt == rtl0);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
