/* Shared closed-loop test world: 6-DOF sim + sensors + EKF + vehicle + spray pump and tank.
 * Header-only, included by one test file at a time. */
#ifndef FC_HARNESS_H
#define FC_HARNESS_H

#include "../core/fc_ekf.h"
#include "../core/fc_est.h"
#include "../core/fc_vehicle.h"
#include "../core/fc_imu.h"
#include "../../sim/fc_sim.h"
#include "../log/fc_log.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define D2R 0.01745329252f
#define DT  0.0025f

static unsigned int seed = 2024u;
static float rnd(void)
{
    seed = seed * 1664525u + 1013904223u;
    return ((float)(seed >> 8) / 8388608.0f) - 1.0f;
}

typedef struct {
    fc_sim_params sp; fc_sim_state s; fc_mixer mx;
    fc_ekf e; fc_vehicle v; fc_inputs in;
    float o[FC_MAX_MOTORS], t, max_alt;
    int   i;
    /* GNSS quality: RTK ~ 0.03 m, plain GNSS ~ 0.5 m */
    float gnss_pos_sd, gnss_vel_sd;
    int   gnss_on;               /* receiver producing fixes */
    float gnss_delay;            /* s the fix lags the aircraft */
    int   gnss_comp;             /* tell the EKF about the delay */
    float gnss_off_n;            /* error added to every fix (glitch / datum jump) */
#define H_HIST 256
    fc_vec3 true_pos[H_HIST], true_vel[H_HIST];
    /* the real pump and tank */
    float dry_mass, tank_l, pump_max_lpm, flow_lpm, sprayed_l;
    /* IMU: 0 = the loop takes one raw sample (no front end), 1 = 2 kHz samples through fc_imu */
    int   imu_mode;
    float vib_acc, vib_gyro;     /* per-motor vibration amplitude at 70 % rotor speed */
    float accel_clip;            /* accelerometer range, m/s^2 (0 = unlimited) */
    int   ekf_vib;               /* pass the IMU clipping ratio to the EKF */
    fc_imu imu;
    /* compass: interference from motor and pump current, and the firmware's compensation */
    fc_vec3 mag_k_thr, mag_k_pump, comp_k_thr, comp_k_pump;
    int   yaw_src;               /* 0 = compass, 1 = dual-antenna GNSS heading */
    float mag_sd;                /* heading noise the EKF is told the compass has, rad */
    int   mag_div;               /* fuse the compass every mag_div loops (multiple of 8) */
    /* downward radar: sees the canopy = terrain (sp.terrain) + crop */
    int   radar_on, radar_div;   /* reading every radar_div loops */
    float radar_sd;              /* m noise */
    float (*crop)(float n, float e);   /* crop height above the ground, m; NULL = bare */
    float radar_fake;            /* > 0: the next reading reports this instead (false echo) */
    fc_log *log;                 /* if set: every EKF input and the vehicle state are logged */
} world;

static const fc_vec3 H_MAG_W = {0.4f, 0, 0.3f};
static const fc_vec3 H_GB = {0.02f, -0.015f, 0.01f}, H_AB = {0.05f, -0.05f, 0.10f};

/* 10 L-class spray drone scaled down: 2.5 kg dry, up to 2.5 L of liquid */
static void world_init(world *w, float tank_l)
{
    fc_sim_default(&w->sp);
    w->dry_mass = 2.5f; w->tank_l = tank_l;
    w->sp.mass = w->dry_mass + tank_l;
    w->sp.tmax = 18.0f; w->sp.arm = 0.25f;
    w->sp.jx = 0.06f; w->sp.jy = 0.06f; w->sp.jz = 0.10f;
    w->sp.ground = 1; w->sp.wind.x = 2.0f; w->sp.wind.y = -2.0f;
    w->pump_max_lpm = 3.3f;              /* the firmware is told 3.0: the loop must correct it */
    w->flow_lpm = 0; w->sprayed_l = 0;
    w->gnss_pos_sd = 0.03f; w->gnss_vel_sd = 0.05f;
    w->gnss_on = 1; w->gnss_delay = 0.0f; w->gnss_comp = 1; w->gnss_off_n = 0.0f;
    w->sp.liquid = tank_l;
    w->imu_mode = 0; w->vib_acc = 0; w->vib_gyro = 0; w->accel_clip = 16.0f * 9.80665f;
    fc_imu_init(&w->imu, 2000.0f, 80.0f, 20.0f, 1);
    fc_imu_set_accel_range(&w->imu, w->accel_clip);
    w->ekf_vib = 1;
    fc_vec3 z0 = {0, 0, 0};
    w->mag_k_thr = z0; w->mag_k_pump = z0; w->comp_k_thr = z0; w->comp_k_pump = z0;
    /* compass trusted at 10 deg, 10 Hz: at 3 deg / 50 Hz the EKF believed a 16 deg interference
     * error over GNSS, rejected GNSS and failed the flight (see test_disturb) */
    w->yaw_src = 0; w->mag_sd = 10.0f*D2R; w->mag_div = 40;
    w->log = 0;
    w->radar_on = 0; w->radar_div = 8; w->radar_sd = 0.03f; w->crop = 0; w->radar_fake = 0;

    fc_mixer_quad_x(&w->mx);
    fc_sim_init(&w->sp, &w->mx, &w->s, 0.0f);
    fc_vec3 z = {0, 0, 0};
    fc_ekf_init(&w->e, fc_quat_identity(), z, z, H_GB);
    fc_vehicle_init(&w->v);
    w->v.alt.hover = 0.5f;               /* rough hover thrust; the integrator learns the rest */
    w->v.rtl_alt = 8.0f;
    fc_spray_refill(&w->v.spray, tank_l);

    fc_inputs in = {0};
    in.mode = FC_MODE_LOITER; in.rc_ok = 1; in.gnss_ok = 1; in.sensors_ok = 1; in.batt_v = 16.0f;
    w->in = in;
    w->t = 0; w->i = 0; w->max_alt = 0;
}

/* rotor imbalance: a force rotating with each rotor, plus a 2x blade-pass component.
 * Amplitude grows with rotor speed squared. tj = time offset inside this loop period. */
static void vibration(const world *w, float tj, fc_vec3 *gv, fc_vec3 *av)
{
    const fc_sim_state *s = &w->s;
    float ref = 0.7f * w->sp.rpm_max;
    for (int k = 0; k < w->mx.n; k++) {
        float hz = s->rotor_hz[k];
        if (hz < 1.0f) continue;
        float ph = s->phase[k] + 6.28318531f * hz * tj, sc = (hz/ref)*(hz/ref);
        float dir = w->mx.yaw[k] > 0 ? 1.0f : -1.0f;
        av->x += w->vib_acc * sc * cosf(ph);
        av->y += w->vib_acc * sc * dir * sinf(ph);
        av->z += 0.5f * w->vib_acc * sc * cosf(2.0f*ph + (float)k);
        gv->x += w->vib_gyro * sc * sinf(ph);
        gv->y += w->vib_gyro * sc * dir * cosf(ph);
        gv->z += 0.3f * w->vib_gyro * sc * sinf(2.0f*ph + (float)k);
    }
}

static float mean_cmd(const world *w)
{
    float m = 0;
    for (int k = 0; k < w->mx.n; k++) m += w->o[k];
    return m / (float)w->mx.n;
}

/* what the compass reads, interference included, before any compensation */
static fc_vec3 mag_raw(const world *w, float thr, float pump)
{
    fc_vec3 mg = fc_sim_to_body(w->s.q, H_MAG_W);
    mg.x += 0.01f*rnd(); mg.y += 0.01f*rnd(); mg.z += 0.01f*rnd();
    mg.x += w->mag_k_thr.x*thr + w->mag_k_pump.x*pump;
    mg.y += w->mag_k_thr.y*thr + w->mag_k_pump.y*pump;
    mg.z += w->mag_k_thr.z*thr + w->mag_k_pump.z*pump;
    return mg;
}

static __attribute__((unused)) float ground_at(const world *w, float n, float e) { return w->sp.terrain ? w->sp.terrain(n, e) : 0.0f; }
/* true height of the aircraft above the crop canopy (above the ground where there is no crop) */
static __attribute__((unused)) float canopy_dist(const world *w)
{
    float n = w->s.pos.x, e = w->s.pos.y;
    return -w->s.pos.z - ground_at(w, n, e) - (w->crop ? w->crop(n, e) : 0.0f);
}

#define T_US(w) ((uint64_t)(w)->i * 2500u)

static void tick(world *w)
{
    fc_sim_state *s = &w->s; fc_ekf *e = &w->e;
    float r, p, y;
    fc_vec3 a, g;
    if (w->imu_mode == 0 && w->vib_acc == 0.0f && w->vib_gyro == 0.0f) {
        a.x = s->sf.x + H_AB.x + 0.3f*rnd(); a.y = s->sf.y + H_AB.y + 0.3f*rnd(); a.z = s->sf.z + H_AB.z + 0.3f*rnd();
        g.x = s->w.x + H_GB.x + 0.005f*rnd(); g.y = s->w.y + H_GB.y + 0.005f*rnd(); g.z = s->w.z + H_GB.z + 0.005f*rnd();
    } else {
        /* the IMU samples 5x per loop (2 kHz) */
        const int sub = 5;
        if (w->imu_mode == 1) fc_imu_set_rpm(&w->imu, s->rotor_hz, w->mx.n);
        for (int j = 0; j < sub; j++) {
            fc_vec3 gv = {0, 0, 0}, av = {0, 0, 0};
            vibration(w, (float)j * DT / (float)sub, &gv, &av);
            a.x = s->sf.x + H_AB.x + 0.3f*rnd() + av.x; a.y = s->sf.y + H_AB.y + 0.3f*rnd() + av.y;
            a.z = s->sf.z + H_AB.z + 0.3f*rnd() + av.z;
            g.x = s->w.x + H_GB.x + 0.005f*rnd() + gv.x; g.y = s->w.y + H_GB.y + 0.005f*rnd() + gv.y;
            g.z = s->w.z + H_GB.z + 0.005f*rnd() + gv.z;
            /* the accelerometer saturates at +-16 g: big vibration gets clipped */
            if (w->accel_clip > 0) {
                float c = w->accel_clip;
                a.x = a.x > c ? c : (a.x < -c ? -c : a.x);
                a.y = a.y > c ? c : (a.y < -c ? -c : a.y);
                a.z = a.z > c ? c : (a.z < -c ? -c : a.z);
            }
            if (w->imu_mode == 1) fc_imu_push(&w->imu, g, a);
        }
        if (w->imu_mode == 1) {
            fc_imu_read(&w->imu, &g, &a);
            if (w->ekf_vib) {
                if (w->log) fc_log_ekf_clip(w->log, T_US(w), w->imu.clip_ratio);
                fc_ekf_set_clipping(e, w->imu.clip_ratio);
            }
            w->in.clip_ratio = w->imu.clip_ratio;
        }                                                      /* else: the last raw sample */
    }
    if (w->log) fc_log_ekf_predict(w->log, T_US(w), g, a, DT);
    fc_ekf_predict(e, g, a, DT);
    if (w->i % 8 == 0) {
        float baro = -s->pos.z + 0.3f*rnd();
        if (w->log) fc_log_ekf_baro(w->log, T_US(w), baro, 0.3f);
        fc_ekf_fuse_baro(e, baro, 0.3f);
        float thr = mean_cmd(w), pump = w->v.pump;
        fc_vec3 mg = mag_raw(w, thr, pump);
        mg.x -= w->comp_k_thr.x*thr + w->comp_k_pump.x*pump;
        mg.y -= w->comp_k_thr.y*thr + w->comp_k_pump.y*pump;
        mg.z -= w->comp_k_thr.z*thr + w->comp_k_pump.z*pump;
        if (w->yaw_src == 0 && (w->i % w->mag_div) == 0) {
            fc_quat_to_euler(e->q, &r, &p, &y);
            float hdg = fc_mag_heading(r, p, mg);
            if (w->log) fc_log_ekf_yaw(w->log, T_US(w), hdg, w->mag_sd);
            fc_ekf_fuse_yaw(e, hdg, w->mag_sd);
        }
    }
    if (w->yaw_src == 1 && w->gnss_on && w->i % 40 == 20) {
        fc_quat_to_euler(s->q, &r, &p, &y);                    /* dual antenna: true heading */
        float hdg = y + 0.5f*D2R*rnd();
        if (w->log) fc_log_ekf_yaw(w->log, T_US(w), hdg, 1.0f*D2R);
        fc_ekf_fuse_yaw(e, hdg, 1.0f*D2R);
    }
    w->true_pos[w->i % H_HIST] = s->pos;
    w->true_vel[w->i % H_HIST] = s->vel;
    if (w->i % 40 == 0 && w->gnss_on) {
        int back = (int)(w->gnss_delay / DT + 0.5f);
        if (back > w->i) back = w->i;
        if (back > H_HIST - 1) back = H_HIST - 1;
        fc_vec3 tp = w->true_pos[(w->i - back) % H_HIST], tv = w->true_vel[(w->i - back) % H_HIST];
        float ps = w->gnss_pos_sd, vs = w->gnss_vel_sd;
        fc_vec3 gv = { tv.x + 2*vs*rnd(), tv.y + 2*vs*rnd(), tv.z + 2*vs*rnd() };
        float pn = tp.x + w->gnss_off_n + 2*ps*rnd();
        float pe = tp.y + 2*ps*rnd();
        float delay = w->gnss_comp ? w->gnss_delay : 0.0f;
        if (w->log) fc_log_ekf_gnss(w->log, T_US(w), gv, pn, pe, vs, ps, delay);
        fc_ekf_fuse_gnss_delayed(e, gv, pn, pe, vs, ps, delay);
    }

    w->in.gnss_ok = fc_ekf_pos_ok(e);    /* the vehicle is told what the EKF can vouch for */
    w->in.q = e->q; w->in.vel = e->vel; w->in.pos = e->pos;
    w->in.gyro.x = g.x - e->bg.x; w->in.gyro.y = g.y - e->bg.y; w->in.gyro.z = g.z - e->bg.z;
    w->in.flow_lpm = w->flow_lpm * (1.0f + 0.02f*rnd());
    w->in.range_new = 0;
    if (w->radar_on && w->i % w->radar_div == 0) {
        float ct = s->q.w*s->q.w - s->q.x*s->q.x - s->q.y*s->q.y + s->q.z*s->q.z;
        w->in.range_m = (canopy_dist(w)) / (ct > 0.1f ? ct : 0.1f) + w->radar_sd*rnd();
        if (w->radar_fake > 0) { w->in.range_m = w->radar_fake; w->radar_fake = 0; }
        w->in.range_new = 1;
    }
    fc_vehicle_update(&w->v, &w->in, DT, w->o);
    if (w->log) fc_log_vehicle(w->log, T_US(w), &w->v, &w->in, w->o, 8);

    /* pump: first-order lag, nothing comes out of an empty tank */
    float target = w->tank_l > 0.0f ? w->pump_max_lpm * w->v.pump : 0.0f;
    w->flow_lpm += (target - w->flow_lpm) * DT / (0.15f + DT);
    if (w->tank_l <= 0.0f) w->flow_lpm = 0.0f;
    float used = w->flow_lpm * DT / 60.0f;
    if (used > w->tank_l) used = w->tank_l;
    w->tank_l -= used; w->sprayed_l += used;
    w->sp.mass = w->dry_mass + w->tank_l;
    w->sp.liquid = w->tank_l;

    fc_sim_step(&w->sp, &w->mx, s, w->o, DT);
    if (-s->pos.z > w->max_alt) w->max_alt = -s->pos.z;
    w->i++; w->t += DT;
}

static void run(world *w, float secs) { for (int n = (int)(secs / DT); n > 0; n--) tick(w); }

/* Compass-motor calibration as an operator would run it: aircraft held on the ground
 * (thrust stays below weight), throttle ramped 0..0.4, then the pump ramped 0..1 with motors off.
 * The slopes go into the compensation the firmware applies in flight. */
static __attribute__((unused)) void compassmot(world *w)
{
    fc_linfit3 ft, fp;
    fc_linfit3_start(&ft); fc_linfit3_start(&fp);
    float cmd[FC_MAX_MOTORS] = {0};
    for (int i = 0; i < 1600; i++) {
        float thr = 0.4f * (float)i / 1600.0f;
        for (int k = 0; k < w->mx.n; k++) cmd[k] = thr;
        fc_sim_step(&w->sp, &w->mx, &w->s, cmd, DT);
        fc_linfit3_add(&ft, thr, mag_raw(w, thr, 0.0f));
    }
    for (int k = 0; k < w->mx.n; k++) cmd[k] = 0.0f;
    for (int i = 0; i < 800; i++) {
        float pump = (float)i / 800.0f;
        fc_sim_step(&w->sp, &w->mx, &w->s, cmd, DT);
        fc_linfit3_add(&fp, pump, mag_raw(w, 0.0f, pump));
    }
    fc_linfit3_slope(&ft, &w->comp_k_thr);
    fc_linfit3_slope(&fp, &w->comp_k_pump);
}

static __attribute__((unused)) float home_dist(const world *w) { return sqrtf(w->s.pos.x*w->s.pos.x + w->s.pos.y*w->s.pos.y); }

/* arm in Loiter and climb to about 5 m */
static __attribute__((unused)) void takeoff(world *w)
{
    w->in.mode = FC_MODE_LOITER; w->in.arm = 0; w->in.throttle = 0; run(w, 1.0f);
    w->in.arm = 1; run(w, 0.5f);
    CHECK(w->v.armed);
    w->in.throttle = 0.8f;
    for (int n = 0; n < 6000 && -w->s.pos.z < 5.0f; n++) tick(w);
    w->in.throttle = 0.5f; run(w, 2.0f);
    CHECK(-w->s.pos.z > 4.0f);
}

#endif
