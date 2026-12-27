/* Bidirectional DShot reply: ESC reply -> line edges as an input-capture timer would record them
 * (with jitter, timer wrap) -> rebuilt bits -> eRPM -> rotor Hz. */
#include "../drivers/fc_dshot.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
static unsigned seed = 7;
static float rnd(void) { seed = seed * 1664525u + 1013904223u; return ((float)(seed >> 8) / 8388608.0f) - 1.0f; }

/* the ESC's line: levels of raw21 from bit 20 down; record a timestamp at every level change */
static int edges(uint32_t raw, float bit_ticks, uint32_t t0, float jitter, uint32_t *t)
{
    int n = 0, prev = 0;                                   /* idle level before the reply */
    for (int b = 20; b >= 0; b--) {
        int lv = (raw >> b) & 1;
        if (lv != prev) t[n++] = t0 + (uint32_t)lroundf((20 - b) * bit_ticks + jitter * bit_ticks * rnd());
        prev = lv;
    }
    return n;
}

int main(void)
{
    const float bit = 200e6f / 750e3f;                     /* 200 MHz timer, DShot600 reply */
    int ok = 0, total = 0, rejected_bad = 0, tests_bad = 0;
    float worst = 0;
    for (int i = 0; i < 4000; i++) {
        uint32_t period = i == 0 ? 0 : 40 + (uint32_t)(i * 37 % 60000);     /* 0 = stopped */
        uint32_t raw = fc_dshot_encode_reply(period), t[32], got, p;
        int n = edges(raw, bit, 0xFFFFF000u + (uint32_t)i * 977u, 0.15f, t);   /* crosses the 32-bit wrap */
        total++;
        if (fc_dshot_edges_to_raw(t, n, bit, &got) && fc_dshot_decode_reply(got, &p)) {
            uint32_t want; fc_dshot_decode_reply(raw, &want);
            if (p == want) ok++;
            if (want) { float e = fabsf((float)p - (float)period) / (float)period; if (e > worst) worst = e; }
        }
        /* drop one edge: must not decode to a wrong RPM */
        if (n > 3) {
            for (int k = 2; k < n - 1; k++) t[k] = t[k+1];
            tests_bad++;
            if (!fc_dshot_edges_to_raw(t, n - 1, bit, &got) || !fc_dshot_decode_reply(got, &p)) rejected_bad++;
        }
    }
    printf("bidir    : %d / %d replies decoded with +-15%% edge jitter across the timer wrap, eRPM quantisation <= %.2f%%; "
           "a lost edge rejected in %d / %d cases\n", ok, total, 100 * worst, rejected_bad, tests_bad);
    CHECK(ok == total && worst < 0.01f && rejected_bad == tests_bad);
    uint32_t p; fc_dshot_decode_reply(fc_dshot_encode_reply(714), &p);
    printf("           period %u us on a 14-pole motor = %.1f rotor Hz\n", (unsigned)p, fc_dshot_rotor_hz(p, 14));
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
