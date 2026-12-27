/* Position hold on the EKF in wind: hold, fly to a new point, then survive a wind reversal. */
#include "../core/fc_ekf.h"
#include "../core/fc_est.h"
#include "../core/fc_alt.h"
#include "../core/fc_pos.h"
#include "../../sim/fc_sim.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f

static unsigned int seed = 99u;
static float rnd(void)
{
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 8388608.0f) - 1.0f;
}

static float hdist(fc_vec3 a, float n, float e) { return sqrtf((a.x-n)*(a.x-n) + (a.y-e)*(a.y-e)); }

int main(void)
{
    const float dt = 0.0025f;
    const fc_vec3 mag_w = {0.4f, 0, 0.3f};
    const fc_vec3 gbias = {0.02f, -0.015f, 0.01f}, abias = {0.05f, -0.05f, 0.10f};

    fc_sim_params sp; fc_sim_default(&sp);
    sp.wind.x = 3.0f; sp.wind.y = -4.0f;             /* 5 m/s wind from the start */
    fc_mixer mx; fc_mixer_quad_x(&mx);
    fc_sim_state s; fc_sim_init(&sp, &mx, &s, 10.0f);

    fc_ekf e;
    fc_vec3 v0 = {0, 0, 0}, p0 = {0, 0, -10.0f};
    fc_ekf_init(&e, fc_quat_identity(), v0, p0, gbias);   /* gyro already calibrated */

    fc_att_ctrl ac = {6.0f, 3.0f, 3.5f, 2.0f};
    fc_pid pr, pp, py;
    fc_pid_init(&pr, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&pp, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&py, 0.60f, 0.05f, 0.0f,   0.2f, 1.0f, 0.3f);
    fc_alt_ctrl alt; fc_alt_init(&alt, 0.40f);
    fc_pos_ctrl pc; fc_pos_init(&pc);

    float o[FC_MAX_MOTORS] = {0}, r, p, y;
    float start_dev = 0, hold_err = 0, max_speed = 0, overshoot = 0, arrive_t = -1;
    float err_35 = 0, gust_dev = 0, end_err = 0, alt_err = 0, max_tilt = 0;
    int sat = 0, bad = 0;

    for (int i = 0; i < 20000; i++) {                /* 50 s */
        float t = i * dt;
        if (i == 14000) { sp.wind.x = -4.0f; sp.wind.y = 3.0f; }   /* wind reverses at 35 s */

        fc_vec3 a = { s.sf.x + abias.x + 0.3f*rnd(), s.sf.y + abias.y + 0.3f*rnd(),
                      s.sf.z + abias.z + 0.3f*rnd() };
        fc_vec3 g = { s.w.x + gbias.x + 0.005f*rnd(), s.w.y + gbias.y + 0.005f*rnd(),
                      s.w.z + gbias.z + 0.005f*rnd() };
        fc_ekf_predict(&e, g, a, dt);
        if (i % 8 == 0) {
            fc_ekf_fuse_baro(&e, -s.pos.z + 0.3f*rnd(), 0.3f);
            fc_vec3 mg = fc_sim_to_body(s.q, mag_w);
            mg.x += 0.01f*rnd(); mg.y += 0.01f*rnd(); mg.z += 0.01f*rnd();
            fc_quat_to_euler(e.q, &r, &p, &y);
            fc_ekf_fuse_yaw(&e, fc_mag_heading(r, p, mg), 3.0f*D2R);
        }
        if (i % 40 == 0) {
            fc_vec3 gv = { s.vel.x + 0.1f*rnd(), s.vel.y + 0.1f*rnd(), s.vel.z + 0.1f*rnd() };
            fc_ekf_fuse_gnss(&e, gv, s.pos.x + 0.5f*rnd(), s.pos.y + 0.5f*rnd(), 0.1f, 0.5f);
        }

        /* mission: hold (0,0) at 10 m, then go to (20,10) at 12 m facing east */
        fc_vec3 psp = {0, 0, 0}; float alt_sp = 10.0f, yaw_sp = 0.0f;
        if (t >= 15.0f) { psp.x = 20.0f; psp.y = 10.0f; alt_sp = 12.0f; yaw_sp = 90*D2R; }

        fc_quat qd = fc_pos_update(&pc, psp, e.pos, e.vel, yaw_sp, dt);
        fc_vec3 rs = fc_att_rate_setpoint(&ac, e.q, qd);
        float cr = fc_pid_update(&pr, rs.x, g.x - e.bg.x, dt, sat);
        float cp = fc_pid_update(&pp, rs.y, g.y - e.bg.y, dt, sat);
        float cy = fc_pid_update(&py, rs.z, g.z - e.bg.z, dt, sat);
        float th = fc_alt_update(&alt, alt_sp, -e.pos.z, -e.vel.z, e.q, dt, sat);
        sat = fc_mixer_run(&mx, cr, cp, cy, th, o);
        for (int k = 0; k < mx.n; k++) if (!(o[k] >= 0.0f && o[k] <= 1.0f)) bad = 1;

        fc_sim_step(&sp, &mx, &s, o, dt);

        /* metrics, all on the TRUE state */
        float d = hdist(s.pos, psp.x, psp.y);
        float spd = sqrtf(s.vel.x*s.vel.x + s.vel.y*s.vel.y);
        float tilt = acosf(s.q.w*s.q.w - s.q.x*s.q.x - s.q.y*s.q.y + s.q.z*s.q.z) / D2R;
        if (tilt > max_tilt) max_tilt = tilt;
        if (t < 10.0f && d > start_dev) start_dev = d;
        if (t >= 10.0f && t < 15.0f && d > hold_err) hold_err = d;
        if (t >= 15.0f && t < 35.0f) {
            if (spd > max_speed) max_speed = spd;
            if (arrive_t < 0 && d < 0.5f) arrive_t = t - 15.0f;
            if (arrive_t >= 0 && d > overshoot) overshoot = d;
        }
        if (i == 13999) err_35 = d;
        if (t >= 35.0f && d > gust_dev) gust_dev = d;
        if (t >= 48.0f && d > end_err) end_err = d;
        if (t >= 25.0f && fabsf(-s.pos.z - 12.0f) > alt_err) alt_err = fabsf(-s.pos.z - 12.0f);
    }

    fc_quat_to_euler(s.q, &r, &p, &y);
    printf("hold in 5 m/s wind : pushed %.2f m at the start, then within %.2f m (10-15 s)\n", start_dev, hold_err);
    printf("fly 22.4 m         : reached in %.1f s, top speed %.2f m/s, overshoot %.2f m, error at 35 s %.2f m\n",
           arrive_t, max_speed, overshoot, err_35);
    printf("wind reverses      : pushed %.2f m, back within %.2f m (48-50 s)\n", gust_dev, end_err);
    printf("altitude 25-50 s   : error max %.2f m; yaw at end %.1f deg (target 90); max tilt %.1f deg\n",
           alt_err, y/D2R, max_tilt);

    CHECK(!bad);
    CHECK(hold_err < 0.5f);
    CHECK(arrive_t > 0 && arrive_t < 15.0f);
    CHECK(max_speed < 5.5f);
    CHECK(overshoot < 1.5f);
    CHECK(err_35 < 0.5f);
    CHECK(gust_dev < 4.0f);
    CHECK(end_err < 0.5f);
    CHECK(alt_err < 0.5f);
    CHECK(fabsf(y/D2R - 90.0f) < 2.0f);
    CHECK(max_tilt < 30.0f);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
