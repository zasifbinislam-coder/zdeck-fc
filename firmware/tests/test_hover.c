/* 6-DOF flight: altitude hold + attitude control on estimated attitude.
 * Accelerometer is realistic (reads thrust+drag, not gravity), so this also shows
 * how far a Mahony filter is pulled off during sustained acceleration. */
#include "../core/fc_est.h"
#include "../core/fc_alt.h"
#include "../../sim/fc_sim.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f

static unsigned int seed = 4242u;
static float rnd(void)
{
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 8388608.0f) - 1.0f;
}

static float qerr_deg(fc_quat a, fc_quat b)
{
    fc_quat e = fc_quat_mul(fc_quat_conj(a), b);
    float w = fabsf(e.w); if (w > 1.0f) w = 1.0f;
    return 2.0f * acosf(w) / D2R;
}

int main(void)
{
    const float dt = 0.0025f;
    const fc_vec3 mag_w = {0.4f, 0, 0.3f}, bias = {0.02f, -0.015f, 0.01f};

    fc_sim_params sp; fc_sim_default(&sp);
    fc_mixer mx; fc_mixer_quad_x(&mx);
    fc_sim_state s; fc_sim_init(&sp, &mx, &s, 10.0f);

    fc_mahony est; fc_mahony_init(&est, 0.3f, 0.02f, 1.0f);
    /* pre-arm gyro calibration, as real firmware does: average 2 s of gyro while still on the ground.
     * Without it the in-flight error reaches ~9 deg, because in flight the accelerometer reads
     * thrust (always along body z), not gravity, so it cannot correct a large bias quickly. */
    for (int i = 0; i < 800; i++) {
        est.bias.x += (bias.x + 0.005f*rnd()) / 800.0f;
        est.bias.y += (bias.y + 0.005f*rnd()) / 800.0f;
        est.bias.z += (bias.z + 0.005f*rnd()) / 800.0f;
    }
    fc_att_ctrl ac = {6.0f, 3.0f, 3.5f, 2.0f};
    fc_pid pr, pp, py;
    fc_pid_init(&pr, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&pp, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&py, 0.60f, 0.05f, 0.0f,   0.2f, 1.0f, 0.3f);
    fc_alt_ctrl alt; fc_alt_init(&alt, 0.40f);       /* true hover is ~0.46: must be learned */

    float o[FC_MAX_MOTORS] = {0}, hold_err = 0, est_err_level = 0, est_err_tilt = 0;
    float alt_at_25 = 0, r, p, y;
    int sat = 0, bad = 0;

    for (int i = 0; i < 16000; i++) {                /* 40 s */
        float t = i * dt;

        /* sensors */
        fc_vec3 a  = { s.sf.x + 0.3f*rnd(), s.sf.y + 0.3f*rnd(), s.sf.z + 0.3f*rnd() };
        fc_vec3 g  = { s.w.x + bias.x + 0.005f*rnd(), s.w.y + bias.y + 0.005f*rnd(),
                       s.w.z + bias.z + 0.005f*rnd() };
        fc_vec3 mg = fc_sim_to_body(s.q, mag_w);
        float alt_m   = -s.pos.z + 0.10f*rnd();      /* stand-in for baro/EKF height */
        float climb_m = -s.vel.z + 0.10f*rnd();      /* stand-in for EKF climb rate */
        fc_mahony_update(&est, g, a, &mg, dt);

        /* mission */
        float alt_sp; fc_quat qd;
        if      (t < 10.0f) { alt_sp = 10.0f; qd = fc_quat_identity(); }
        else if (t < 25.0f) { alt_sp = 15.0f; qd = fc_quat_from_euler(10*D2R, 0, 45*D2R); }
        else                { alt_sp = 12.0f; qd = fc_quat_from_euler(0, 0, 45*D2R); }

        /* control */
        fc_vec3 rs = fc_att_rate_setpoint(&ac, est.q, qd);
        float cr = fc_pid_update(&pr, rs.x, g.x - est.bias.x, dt, sat);
        float cp = fc_pid_update(&pp, rs.y, g.y - est.bias.y, dt, sat);
        float cy = fc_pid_update(&py, rs.z, g.z - est.bias.z, dt, sat);
        float th = fc_alt_update(&alt, alt_sp, alt_m, climb_m, est.q, dt, sat);
        sat = fc_mixer_run(&mx, cr, cp, cy, th, o);
        for (int k = 0; k < mx.n; k++) if (!(o[k] >= 0.0f && o[k] <= 1.0f)) bad = 1;

        fc_sim_step(&sp, &mx, &s, o, dt);

        /* metrics */
        float e = qerr_deg(est.q, s.q);
        if (t > 5.0f && t < 10.0f) {
            float ae = fabsf(-s.pos.z - 10.0f);
            if (ae > hold_err) hold_err = ae;
            if (e > est_err_level) est_err_level = e;
        }
        if (t >= 10.0f && t < 25.0f && e > est_err_tilt) est_err_tilt = e;
        if (i == 9999) alt_at_25 = -s.pos.z;
    }

    fc_quat_to_euler(s.q, &r, &p, &y);
    printf("hover 5-10 s : alt error max %.2f m, estimator error max %.2f deg\n", hold_err, est_err_level);
    printf("climb + 10 deg roll: alt at 25 s %.2f m (target 15), estimator error max %.2f deg\n",
           alt_at_25, est_err_tilt);
    printf("end 40 s     : alt %.2f m (target 12), roll %.2f pitch %.2f yaw %.2f deg (target 0/0/45)\n",
           -s.pos.z, r/D2R, p/D2R, y/D2R);
    printf("horizontal drift (no position control yet): %.1f m, speed %.1f m/s\n",
           sqrtf(s.pos.x*s.pos.x + s.pos.y*s.pos.y), sqrtf(s.vel.x*s.vel.x + s.vel.y*s.vel.y));

    CHECK(!bad);
    CHECK(hold_err < 0.5f);
    CHECK(est_err_level < 1.5f);
    CHECK(fabsf(alt_at_25 - 15.0f) < 0.5f);
    CHECK(fabsf(-s.pos.z - 12.0f) < 0.5f);
    /* the controller must make the ESTIMATED attitude reach the target */
    float er, ep, ey;
    fc_quat_to_euler(est.q, &er, &ep, &ey);
    printf("estimated at end: roll %.2f pitch %.2f yaw %.2f deg\n", er/D2R, ep/D2R, ey/D2R);
    CHECK(fabsf(er/D2R) < 1.0f && fabsf(ep/D2R) < 1.0f && fabsf(ey/D2R - 45.0f) < 1.0f);
    /* KNOWN LIMITATION, not a pass mark: while the vehicle accelerates sideways the Mahony
     * estimate is pulled ~10 deg off, and the true attitude is wrong by the same amount.
     * These bounds only catch it getting worse. The EKF (GNSS velocity aided) must bring both under 2 deg. */
    CHECK(est_err_tilt < 12.0f);
    CHECK(fabsf(y/D2R - 45.0f) < 6.0f && fabsf(r/D2R) < 6.0f && fabsf(p/D2R) < 6.0f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
