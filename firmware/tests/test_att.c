#include "../core/fc_att.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f

int main(void)
{
    /* quaternion <-> euler round trip */
    float r, p, y;
    fc_quat q = fc_quat_from_euler(0.3f, -0.2f, 1.0f);
    fc_quat_to_euler(q, &r, &p, &y);
    CHECK(fabsf(r - 0.3f) < 1e-4f && fabsf(p + 0.2f) < 1e-4f && fabsf(y - 1.0f) < 1e-4f);

    /* integrate 1 rad/s roll for 1 s -> roll ~ 1 rad */
    fc_quat qi = fc_quat_identity();
    fc_vec3 g = {1, 0, 0};
    for (int i = 0; i < 1000; i++) qi = fc_quat_integrate(qi, g, 0.001f);
    fc_quat_to_euler(qi, &r, &p, &y);
    CHECK(fabsf(r - 1.0f) < 1e-3f);

    /* shortest-path: error across the +-180 yaw wrap must not spin the long way */
    fc_att_ctrl c = {6.0f, 3.0f, 3.5f, 2.0f};
    fc_quat a = fc_quat_from_euler(0, 0, 179*D2R), b = fc_quat_from_euler(0, 0, -179*D2R);
    fc_vec3 rs = fc_att_rate_setpoint(&c, a, b);
    CHECK(rs.z > 0.0f);

    /* Closed loop: 20 deg roll step, cascaded attitude P -> rate PID -> mixer -> rigid body */
    fc_mixer m; fc_mixer_quad_x(&m);
    fc_pid pr, pp, py;
    fc_pid_init(&pr, 0.15f, 0.05f, 0.003f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&pp, 0.15f, 0.05f, 0.003f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&py, 0.20f, 0.02f, 0.0f,   0.2f, 1.0f, 0.3f);

    const float J = 0.02f, MAXTQ = 4.0f, dt = 0.0025f;   /* kg m^2, N m for cmd=1 */
    fc_quat qa = fc_quat_identity(), qd = fc_quat_from_euler(20*D2R, 0, 0);
    fc_vec3 w = {0, 0, 0};
    float peak = 0, o[FC_MAX_MOTORS];

    for (int i = 0; i < 4000; i++) {                      /* 10 s */
        fc_vec3 sp = fc_att_rate_setpoint(&c, qa, qd);
        float cr = fc_pid_update(&pr, sp.x, w.x, dt, 0);
        float cp = fc_pid_update(&pp, sp.y, w.y, dt, 0);
        float cy = fc_pid_update(&py, sp.z, w.z, dt, 0);
        int sat = fc_mixer_run(&m, cr, cp, cy, 0.5f, o);
        (void)sat;
        /* torque from motors via the mixer geometry (roll/pitch/yaw coeffs) */
        float tx = 0, ty = 0, tz = 0;
        for (int k = 0; k < m.n; k++) {
            float f = o[k] - 0.5f;
            tx += m.roll[k]*f; ty += m.pitch[k]*f; tz += m.yaw[k]*f;
        }
        w.x += (tx/(float)m.n*MAXTQ/J)*dt;
        w.y += (ty/(float)m.n*MAXTQ/J)*dt;
        w.z += (tz/(float)m.n*MAXTQ/J)*dt;
        qa = fc_quat_integrate(qa, w, dt);
        fc_quat_to_euler(qa, &r, &p, &y);
        if (r > peak) peak = r;
    }
    fc_quat_to_euler(qa, &r, &p, &y);
    printf("roll final %.2f deg, peak %.2f deg\n", r/D2R, peak/D2R);
    CHECK(fabsf(r/D2R - 20.0f) < 0.5f);       /* settles */
    CHECK(peak/D2R < 24.0f);                   /* overshoot < 20 % */
    CHECK(fabsf(p) < 0.01f && fabsf(y) < 0.01f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
