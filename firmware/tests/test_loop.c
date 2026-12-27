/* Full loop: noisy sensors -> Mahony estimator -> attitude P -> rate PID -> mixer -> rigid body.
 * The controller never sees the true attitude. */
#include "../core/fc_est.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f
#define G   9.80665f

static unsigned int seed = 777u;
static float rnd(void)
{
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 8388608.0f) - 1.0f;
}

static fc_vec3 to_body(fc_quat q, fc_vec3 v)
{
    fc_quat p = {0, v.x, v.y, v.z};
    fc_quat r = fc_quat_mul(fc_quat_mul(fc_quat_conj(q), p), q);
    fc_vec3 o = {r.x, r.y, r.z};
    return o;
}

int main(void)
{
    const float dt = 0.0025f, J = 0.02f, MAXTQ = 4.0f;
    const fc_vec3 up_w = {0, 0, -G}, mag_w = {0.4f, 0, 0.3f}, bias = {0.02f, -0.015f, 0.01f};

    fc_mixer mx; fc_mixer_quad_x(&mx);
    fc_att_ctrl c = {6.0f, 3.0f, 3.5f, 2.0f};
    fc_pid pr, pp, py;
    fc_pid_init(&pr, 0.15f, 0.05f, 0.003f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&pp, 0.15f, 0.05f, 0.003f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&py, 0.20f, 0.02f, 0.0f,   0.2f, 1.0f, 0.3f);

    fc_quat qt = fc_quat_identity();            /* truth */
    fc_vec3 w = {0, 0, 0};
    fc_mahony est; fc_mahony_init(&est, 1.0f, 0.1f, 1.0f);

    float o[FC_MAX_MOTORS], r, p, y, worst_est = 0;
    for (int i = 0; i < 16000; i++) {           /* 40 s */
        float t = i * dt;
        /* sensors */
        fc_vec3 a = to_body(qt, up_w), mg = to_body(qt, mag_w);
        a.x += 0.3f*rnd(); a.y += 0.3f*rnd(); a.z += 0.3f*rnd();
        fc_vec3 g = { w.x + bias.x + 0.005f*rnd(), w.y + bias.y + 0.005f*rnd(),
                      w.z + bias.z + 0.005f*rnd() };
        fc_mahony_update(&est, g, a, &mg, dt);

        /* setpoint: level for 20 s (estimator settles), then roll 20, pitch -10, yaw 30 */
        fc_quat qd = t < 20.0f ? fc_quat_identity()
                               : fc_quat_from_euler(20*D2R, -10*D2R, 30*D2R);
        fc_vec3 sp = fc_att_rate_setpoint(&c, est.q, qd);
        float cr = fc_pid_update(&pr, sp.x, g.x - est.bias.x, dt, 0);
        float cp = fc_pid_update(&pp, sp.y, g.y - est.bias.y, dt, 0);
        float cy = fc_pid_update(&py, sp.z, g.z - est.bias.z, dt, 0);
        fc_mixer_run(&mx, cr, cp, cy, 0.5f, o);

        /* plant */
        float tx = 0, ty = 0, tz = 0;
        for (int k = 0; k < mx.n; k++) {
            float f = o[k] - 0.5f;
            tx += mx.roll[k]*f; ty += mx.pitch[k]*f; tz += mx.yaw[k]*f;
        }
        w.x += tx/(float)mx.n*MAXTQ/J*dt;
        w.y += ty/(float)mx.n*MAXTQ/J*dt;
        w.z += tz/(float)mx.n*MAXTQ/J*dt;
        qt = fc_quat_integrate(qt, w, dt);

        if (t > 10.0f) {
            fc_quat e = fc_quat_mul(fc_quat_conj(est.q), qt);
            float ew = fabsf(e.w); if (ew > 1.0f) ew = 1.0f;
            float ed = 2.0f*acosf(ew)/D2R;
            if (ed > worst_est) worst_est = ed;
        }
    }
    fc_quat_to_euler(qt, &r, &p, &y);
    printf("true attitude: roll %.2f pitch %.2f yaw %.2f deg (target 20 / -10 / 30)\n",
           r/D2R, p/D2R, y/D2R);
    printf("worst estimator error after 10 s: %.2f deg\n", worst_est);
    CHECK(fabsf(r/D2R - 20.0f) < 1.0f);
    CHECK(fabsf(p/D2R + 10.0f) < 1.0f);
    CHECK(fabsf(y/D2R - 30.0f) < 1.5f);
    CHECK(worst_est < 2.0f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
