#include "../core/fc_est.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f
#define G   9.80665f

/* deterministic noise, roughly uniform in [-1,1] */
static unsigned int seed = 12345u;
static float rnd(void)
{
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 8388608.0f) - 1.0f;
}

static fc_vec3 body_down(fc_quat q)
{
    fc_vec3 d = { 2.0f*(q.x*q.z - q.w*q.y), 2.0f*(q.y*q.z + q.w*q.x),
                  q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z };
    return d;
}

/* world -> body rotation of a vector */
static fc_vec3 to_body(fc_quat q, fc_vec3 v)
{
    fc_quat p = {0, v.x, v.y, v.z};
    fc_quat r = fc_quat_mul(fc_quat_mul(fc_quat_conj(q), p), q);
    fc_vec3 o = {r.x, r.y, r.z};
    return o;
}

static fc_vec3 sim_accel(fc_quat q, float noise)
{
    fc_vec3 d = body_down(q);
    fc_vec3 a = { -G*d.x + noise*rnd(), -G*d.y + noise*rnd(), -G*d.z + noise*rnd() };
    return a;
}

static fc_vec3 sim_mag(fc_quat q, float noise)
{
    fc_vec3 mw = {0.4f, 0.0f, 0.3f};            /* north + down component */
    fc_vec3 m = to_body(q, mw);
    m.x += noise*rnd(); m.y += noise*rnd(); m.z += noise*rnd();
    return m;
}

static float err_deg(fc_quat a, fc_quat b)
{
    fc_quat e = fc_quat_mul(fc_quat_conj(a), b);
    float w = fabsf(e.w); if (w > 1.0f) w = 1.0f;
    return 2.0f * acosf(w) / D2R;
}

int main(void)
{
    const float dt = 0.002f;                    /* 500 Hz */
    fc_mahony m;

    /* 1. static alignment from accel + mag */
    fc_quat qt = fc_quat_from_euler(0.2f, -0.1f, 0.7f);
    fc_vec3 a = sim_accel(qt, 0), mg = sim_mag(qt, 0);
    fc_mahony_init(&m, 1.0f, 0.1f, 1.0f);
    fc_mahony_align(&m, a, &mg);
    CHECK(err_deg(m.q, qt) < 0.05f);

    /* 2. convergence from a wrong start, with gyro bias + noise, vehicle static */
    qt = fc_quat_from_euler(15*D2R, -10*D2R, 40*D2R);
    fc_vec3 bias = {0.02f, -0.01f, 0.015f};
    fc_mahony_init(&m, 1.0f, 0.1f, 1.0f);
    for (int i = 0; i < 45000; i++) {           /* 90 s */
        fc_vec3 g = { bias.x + 0.005f*rnd(), bias.y + 0.005f*rnd(), bias.z + 0.005f*rnd() };
        a = sim_accel(qt, 0.3f); mg = sim_mag(qt, 0.01f);
        fc_mahony_update(&m, g, a, &mg, dt);
    }
    printf("static: err %.3f deg, bias est %.4f %.4f %.4f\n",
           err_deg(m.q, qt), m.bias.x, m.bias.y, m.bias.z);
    CHECK(err_deg(m.q, qt) < 1.0f);
    CHECK(fabsf(m.bias.x - bias.x) < 0.004f);
    CHECK(fabsf(m.bias.y - bias.y) < 0.004f);
    CHECK(fabsf(m.bias.z - bias.z) < 0.004f);

    /* 3. tracking while the vehicle rotates (bias still present) */
    float worst = 0;
    for (int i = 0; i < 30000; i++) {           /* 60 s */
        float t = i * dt;
        fc_vec3 w = { 1.0f*sinf(3.1f*t), 0.6f*sinf(1.9f*t + 0.5f), 0.2f*sinf(0.7f*t) };
        qt = fc_quat_integrate(qt, w, dt);
        fc_vec3 g = { w.x + bias.x + 0.005f*rnd(), w.y + bias.y + 0.005f*rnd(),
                      w.z + bias.z + 0.005f*rnd() };
        a = sim_accel(qt, 0.3f); mg = sim_mag(qt, 0.01f);
        fc_mahony_update(&m, g, a, &mg, dt);
        float e = err_deg(m.q, qt);
        if (e > worst) worst = e;
    }
    printf("dynamic: worst err %.3f deg\n", worst);
    CHECK(worst < 2.0f);

    /* 4. accel gate: a 2 g sample must be ignored */
    fc_mahony_init(&m, 1.0f, 0.1f, 1.0f);
    fc_vec3 zero = {0, 0, 0}, bad = {2*G, 0, 0};
    for (int i = 0; i < 500; i++) fc_mahony_update(&m, zero, bad, 0, dt);
    CHECK(!m.accel_ok);
    CHECK(err_deg(m.q, fc_quat_identity()) < 1e-3f);

    /* 5. pre-arm gyro calibration: accepts a still vehicle, refuses a moving one */
    fc_gyrocal gc; fc_vec3 bc = {9, 9, 9};
    fc_gyrocal_start(&gc);
    for (int i = 0; i < 1000; i++) {
        fc_vec3 g = { bias.x + 0.005f*rnd(), bias.y + 0.005f*rnd(), bias.z + 0.005f*rnd() };
        fc_gyrocal_add(&gc, g);
    }
    CHECK(fc_gyrocal_finish(&gc, 0.05f, &bc));
    CHECK(fabsf(bc.x - bias.x) < 0.001f && fabsf(bc.y - bias.y) < 0.001f && fabsf(bc.z - bias.z) < 0.001f);

    fc_vec3 keep = bc;
    fc_gyrocal_start(&gc);
    for (int i = 0; i < 1000; i++) {
        fc_vec3 g = { bias.x + 0.2f*sinf(i*0.01f), bias.y, bias.z };   /* being carried */
        fc_gyrocal_add(&gc, g);
    }
    CHECK(!fc_gyrocal_finish(&gc, 0.05f, &bc));
    CHECK(bc.x == keep.x);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
