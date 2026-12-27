/* Same 6-DOF flight as test_hover, but flown on the EKF (IMU + GNSS + baro + mag heading).
 * Adds accelerometer bias, a wrong initial attitude, and a 2 s GNSS glitch. */
#include "../core/fc_ekf.h"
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

static float dist3(fc_vec3 a, fc_vec3 b)
{
    return sqrtf((a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y) + (a.z-b.z)*(a.z-b.z));
}

int main(void)
{
    const float dt = 0.0025f;
    const fc_vec3 mag_w = {0.4f, 0, 0.3f};
    const fc_vec3 gbias = {0.02f, -0.015f, 0.01f}, abias = {0.05f, -0.05f, 0.10f};

    fc_sim_params sp; fc_sim_default(&sp);
    fc_mixer mx; fc_mixer_quad_x(&mx);
    fc_sim_state s; fc_sim_init(&sp, &mx, &s, 10.0f);

    /* pre-arm gyro calibration on the ground */
    fc_gyrocal gc; fc_vec3 bg0 = {0, 0, 0};
    fc_gyrocal_start(&gc);
    for (int i = 0; i < 800; i++) {
        fc_vec3 g = { gbias.x + 0.005f*rnd(), gbias.y + 0.005f*rnd(), gbias.z + 0.005f*rnd() };
        fc_gyrocal_add(&gc, g);
    }
    CHECK(fc_gyrocal_finish(&gc, 0.05f, &bg0));

    /* EKF starts with a deliberately wrong attitude: 2 deg roll, -2 deg pitch, 5 deg yaw */
    fc_ekf e;
    fc_vec3 v0 = {0, 0, 0}, p0 = {0, 0, -10.0f};
    fc_ekf_init(&e, fc_quat_from_euler(2*D2R, -2*D2R, 5*D2R), v0, p0, bg0);

    fc_att_ctrl ac = {6.0f, 3.0f, 3.5f, 2.0f};
    fc_pid pr, pp, py;
    fc_pid_init(&pr, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&pp, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&py, 0.60f, 0.05f, 0.0f,   0.2f, 1.0f, 0.3f);
    fc_alt_ctrl alt; fc_alt_init(&alt, 0.40f);

    float o[FC_MAX_MOTORS] = {0};
    float hold_err = 0, att_level = 0, att_tilt = 0, att_glitch = 0, vel_err = 0, pos_err = 0;
    float pos_err_glitch = 0, alt_at_25 = 0, r, p, y;
    int sat = 0, bad = 0;

    for (int i = 0; i < 16000; i++) {                /* 40 s */
        float t = i * dt;

        /* IMU, 400 Hz */
        fc_vec3 a = { s.sf.x + abias.x + 0.3f*rnd(), s.sf.y + abias.y + 0.3f*rnd(),
                      s.sf.z + abias.z + 0.3f*rnd() };
        fc_vec3 g = { s.w.x + gbias.x + 0.005f*rnd(), s.w.y + gbias.y + 0.005f*rnd(),
                      s.w.z + gbias.z + 0.005f*rnd() };
        fc_ekf_predict(&e, g, a, dt);

        /* baro + mag heading, 50 Hz */
        if (i % 8 == 0) {
            fc_ekf_fuse_baro(&e, -s.pos.z + 0.3f*rnd(), 0.3f);
            fc_vec3 mg = fc_sim_to_body(s.q, mag_w);
            mg.x += 0.01f*rnd(); mg.y += 0.01f*rnd(); mg.z += 0.01f*rnd();
            fc_quat_to_euler(e.q, &r, &p, &y);
            fc_ekf_fuse_yaw(&e, fc_mag_heading(r, p, mg), 3.0f*D2R);
        }

        /* GNSS, 10 Hz. Between 30 s and 32 s it reports a 30 m / 5 m/s wrong fix. */
        int glitch = t >= 30.0f && t < 32.0f;
        if (i % 40 == 0) {
            fc_vec3 gv = { s.vel.x + 0.1f*rnd(), s.vel.y + 0.1f*rnd(), s.vel.z + 0.1f*rnd() };
            float gn = s.pos.x + 0.5f*rnd(), ge = s.pos.y + 0.5f*rnd();
            if (glitch) { gn += 30.0f; gv.x += 5.0f; }
            fc_ekf_fuse_gnss(&e, gv, gn, ge, 0.1f, 0.5f);
        }

        /* mission */
        float alt_sp; fc_quat qd;
        if      (t < 10.0f) { alt_sp = 10.0f; qd = fc_quat_identity(); }
        else if (t < 25.0f) { alt_sp = 15.0f; qd = fc_quat_from_euler(10*D2R, 0, 45*D2R); }
        else                { alt_sp = 12.0f; qd = fc_quat_from_euler(0, 0, 45*D2R); }

        /* control: everything comes from the EKF */
        fc_vec3 rs = fc_att_rate_setpoint(&ac, e.q, qd);
        float cr = fc_pid_update(&pr, rs.x, g.x - e.bg.x, dt, sat);
        float cp = fc_pid_update(&pp, rs.y, g.y - e.bg.y, dt, sat);
        float cy = fc_pid_update(&py, rs.z, g.z - e.bg.z, dt, sat);
        float th = fc_alt_update(&alt, alt_sp, -e.pos.z, -e.vel.z, e.q, dt, sat);
        sat = fc_mixer_run(&mx, cr, cp, cy, th, o);
        for (int k = 0; k < mx.n; k++) if (!(o[k] >= 0.0f && o[k] <= 1.0f)) bad = 1;

        fc_sim_step(&sp, &mx, &s, o, dt);

        /* metrics */
        float ae = qerr_deg(e.q, s.q);
        if (t > 5.0f && t < 10.0f) {
            float he = fabsf(-s.pos.z - 10.0f);
            if (he > hold_err) hold_err = he;
            if (ae > att_level) att_level = ae;
        }
        if (t >= 10.0f && t < 25.0f && ae > att_tilt) att_tilt = ae;
        if (t >= 30.0f && t < 33.0f) {
            if (ae > att_glitch) att_glitch = ae;
            float pe = dist3(e.pos, s.pos);
            if (pe > pos_err_glitch) pos_err_glitch = pe;
        }
        if (t > 5.0f) {
            float ve = dist3(e.vel, s.vel), pe = dist3(e.pos, s.pos);
            if (ve > vel_err) vel_err = ve;
            if (pe > pos_err) pos_err = pe;
        }
        if (i == 9999) alt_at_25 = -s.pos.z;
    }

    fc_quat_to_euler(s.q, &r, &p, &y);
    printf("hover 5-10 s : alt error max %.2f m, attitude estimate error max %.2f deg\n", hold_err, att_level);
    printf("climb + 10 deg roll: alt at 25 s %.2f m (target 15), attitude estimate error max %.2f deg\n",
           alt_at_25, att_tilt);
    printf("end 40 s     : alt %.2f m (target 12), true roll %.2f pitch %.2f yaw %.2f deg (target 0/0/45)\n",
           -s.pos.z, r/D2R, p/D2R, y/D2R);
    printf("after 5 s    : velocity estimate error max %.2f m/s, position estimate error max %.2f m\n",
           vel_err, pos_err);
    printf("GNSS glitch  : %u fixes rejected (20 bad ones sent), position error max %.2f m, attitude %.2f deg\n",
           e.rejects_gnss, pos_err_glitch, att_glitch);
    printf("other rejects: baro %u, yaw %u\n", e.rejects_baro, e.rejects_yaw);
    printf("gyro bias est  %.4f %.4f %.4f (true %.4f %.4f %.4f)\n",
           e.bg.x, e.bg.y, e.bg.z, gbias.x, gbias.y, gbias.z);
    printf("accel bias est %.3f %.3f %.3f (true %.3f %.3f %.3f)\n",
           e.ba.x, e.ba.y, e.ba.z, abias.x, abias.y, abias.z);

    CHECK(!bad);
    CHECK(hold_err < 0.5f);
    CHECK(att_level < 1.0f);
    CHECK(att_tilt < 2.0f);                          /* Mahony: 9.6 deg here */
    CHECK(fabsf(alt_at_25 - 15.0f) < 0.5f);
    CHECK(fabsf(-s.pos.z - 12.0f) < 0.5f);
    CHECK(fabsf(r/D2R) < 2.0f && fabsf(p/D2R) < 2.0f && fabsf(y/D2R - 45.0f) < 2.0f);
    CHECK(vel_err < 0.5f);
    CHECK(pos_err < 1.5f);
    CHECK(e.rejects_gnss == 20);
    CHECK(e.rejects_baro == 0 && e.rejects_yaw == 0);
    CHECK(fabsf(e.bg.x - gbias.x) < 0.003f && fabsf(e.bg.y - gbias.y) < 0.003f &&
          fabsf(e.bg.z - gbias.z) < 0.003f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
