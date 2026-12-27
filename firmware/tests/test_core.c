#include "../core/fc_core.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    /* PID converges on a simple integrator plant */
    fc_pid p; fc_pid_init(&p, 4.0f, 1.0f, 0.0f, 0.5f, 10.0f, 0.2f);
    float x = 0, dt = 0.001f;
    for (int i = 0; i < 30000; i++) x += fc_pid_update(&p, 1.0f, x, dt, 0) * dt;
    CHECK(fabsf(x - 1.0f) < 0.01f);

    /* Mixer: pure thrust -> equal outputs; roll -> opposing sides */
    fc_mixer m; fc_mixer_quad_x(&m);
    float o[FC_MAX_MOTORS];
    int sat = fc_mixer_run(&m, 0, 0, 0, 0.5f, o);
    CHECK(!sat);
    for (int i = 0; i < 4; i++) CHECK(fabsf(o[i] - 0.5f) < 1e-6f);

    sat = fc_mixer_run(&m, 0.2f, 0, 0, 0.5f, o);
    CHECK(!sat && o[0] < o[2]);

    /* Saturation: high demand at low throttle keeps outputs in range and flags it */
    sat = fc_mixer_run(&m, 1.0f, 1.0f, 1.0f, 0.1f, o);
    CHECK(sat);
    for (int i = 0; i < 4; i++) CHECK(o[i] >= 0.0f && o[i] <= 1.0f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
