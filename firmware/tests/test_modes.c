/* Arming, flight modes and failsafes, flown from the ground on the EKF with a scripted pilot. */
#include "../core/fc_ekf.h"
#include "../core/fc_est.h"
#include "../core/fc_vehicle.h"
#include "../../sim/fc_sim.h"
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
    int i;
} world;

static const fc_vec3 MAG_W = {0.4f, 0, 0.3f};
static const fc_vec3 GB = {0.02f, -0.015f, 0.01f}, AB = {0.05f, -0.05f, 0.10f};

static void world_init(world *w)
{
    fc_sim_default(&w->sp);
    w->sp.ground = 1; w->sp.wind.x = 2.0f; w->sp.wind.y = -2.0f;
    fc_mixer_quad_x(&w->mx);
    fc_sim_init(&w->sp, &w->mx, &w->s, 0.0f);
    fc_vec3 z = {0, 0, 0};
    fc_ekf_init(&w->e, fc_quat_identity(), z, z, GB);
    fc_vehicle_init(&w->v);
    fc_inputs in = {0};
    in.mode = FC_MODE_LOITER; in.rc_ok = 1; in.gnss_ok = 1; in.sensors_ok = 1; in.batt_v = 16.0f;
    w->in = in;
    w->t = 0; w->i = 0; w->max_alt = 0;
}

static void tick(world *w)
{
    fc_sim_state *s = &w->s; fc_ekf *e = &w->e;
    float r, p, y;
    fc_vec3 a = { s->sf.x + AB.x + 0.3f*rnd(), s->sf.y + AB.y + 0.3f*rnd(), s->sf.z + AB.z + 0.3f*rnd() };
    fc_vec3 g = { s->w.x + GB.x + 0.005f*rnd(), s->w.y + GB.y + 0.005f*rnd(), s->w.z + GB.z + 0.005f*rnd() };
    fc_ekf_predict(e, g, a, DT);
    if (w->i % 8 == 0) {
        fc_ekf_fuse_baro(e, -s->pos.z + 0.3f*rnd(), 0.3f);
        fc_vec3 mg = fc_sim_to_body(s->q, MAG_W);
        mg.x += 0.01f*rnd(); mg.y += 0.01f*rnd(); mg.z += 0.01f*rnd();
        fc_quat_to_euler(e->q, &r, &p, &y);
        fc_ekf_fuse_yaw(e, fc_mag_heading(r, p, mg), 3.0f*D2R);
    }
    if (w->i % 40 == 0 && w->in.gnss_ok) {            /* no GNSS data when GNSS is down */
        fc_vec3 gv = { s->vel.x + 0.1f*rnd(), s->vel.y + 0.1f*rnd(), s->vel.z + 0.1f*rnd() };
        fc_ekf_fuse_gnss(e, gv, s->pos.x + 0.5f*rnd(), s->pos.y + 0.5f*rnd(), 0.1f, 0.5f);
    }

    w->in.q = e->q; w->in.vel = e->vel; w->in.pos = e->pos;
    w->in.gyro.x = g.x - e->bg.x; w->in.gyro.y = g.y - e->bg.y; w->in.gyro.z = g.z - e->bg.z;
    fc_vehicle_update(&w->v, &w->in, DT, w->o);
    fc_sim_step(&w->sp, &w->mx, s, w->o, DT);
    if (-s->pos.z > w->max_alt) w->max_alt = -s->pos.z;
    w->i++; w->t += DT;
}

static void run(world *w, float secs) { for (int n = (int)(secs / DT); n > 0; n--) tick(w); }

static int motors_off(const world *w)
{
    for (int k = 0; k < FC_MAX_MOTORS; k++) if (w->o[k] != 0.0f) return 0;
    return 1;
}

static float home_dist(const world *w) { return sqrtf(w->s.pos.x*w->s.pos.x + w->s.pos.y*w->s.pos.y); }

/* arm in the current mode and climb to about 5 m */
static void takeoff(world *w)
{
    run(w, 1.0f);
    w->in.throttle = 0; w->in.arm = 1; run(w, 0.5f);
    CHECK(w->v.armed);
    w->in.throttle = 0.8f;
    for (int n = 0; n < 6000 && -w->s.pos.z < 5.0f; n++) tick(w);
    w->in.throttle = 0.5f; run(w, 3.0f);
    CHECK(-w->s.pos.z > 4.0f);
}

static void fly_north(world *w, float secs)
{
    w->in.pitch = -1.0f; run(w, secs);
    w->in.pitch = 0.0f;  run(w, 3.0f);
}

/* run until disarmed or timeout; returns 1 if it disarmed */
static int wait_disarm(world *w, float timeout)
{
    for (int n = (int)(timeout / DT); n > 0 && w->v.armed; n--) tick(w);
    return !w->v.armed;
}

static int quiet;
#define SAY(...) do { if (!quiet) printf(__VA_ARGS__); } while (0)

static void scenarios(void)
{
    static world w;

    /* ---- pre-arm checks ---- */
    world_init(&w); w.in.throttle = 0.8f; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_THROTTLE));
    world_init(&w); w.in.rc_ok = 0; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_RC));
    world_init(&w); w.in.gnss_ok = 0; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_GNSS));
    world_init(&w); w.in.batt_v = 14.0f; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_BATT));
    world_init(&w); w.in.sensors_ok = 0; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_SENSORS));
    world_init(&w); w.in.mode = FC_MODE_RTL; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_MODE));
    /* a refused attempt must not arm later by itself when the problem goes away */
    world_init(&w); w.in.throttle = 0.8f; w.in.arm = 1; run(&w, 0.2f);
    w.in.throttle = 0; run(&w, 0.5f);
    CHECK(!w.v.armed && motors_off(&w));
    SAY("pre-arm checks: 7 refusals tested\n");

    /* ---- A. normal flight: Loiter take-off, fly out, RTL, auto land + disarm ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    float out_dist = home_dist(&w);
    CHECK(w.v.mode == FC_MODE_LOITER && out_dist > 15.0f);
    w.in.mode = FC_MODE_RTL; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_RTL);
    int ok = wait_disarm(&w, 90.0f);
    SAY("A normal : flew %.1f m out, RTL climbed to %.1f m, landed %.2f m from home, touchdown %.2f m/s, t=%.0f s\n",
           out_dist, w.max_alt, home_dist(&w), w.s.touchdown, w.t);
    CHECK(ok && motors_off(&w));
    CHECK(w.max_alt > 14.0f && home_dist(&w) < 1.0f && w.s.touchdown < 0.8f && -w.s.pos.z < 0.01f);
    /* arm switch is still on: it must not re-arm on its own */
    run(&w, 1.0f); CHECK(!w.v.armed);

    /* ---- B. RC loss far away -> RTL -> land -> disarm; garbage sticks ignored ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.rc_ok = 0; w.in.roll = 1.0f; w.in.throttle = 0.0f; w.in.arm = 0; w.in.kill = 1;
    run(&w, 1.0f);
    CHECK(w.v.armed && w.v.mode == FC_MODE_RTL && (w.v.failsafe & FC_FS_RC));
    ok = wait_disarm(&w, 90.0f);
    SAY("B RC loss: RTL, landed %.2f m from home, touchdown %.2f m/s\n", home_dist(&w), w.s.touchdown);
    CHECK(ok && home_dist(&w) < 1.0f && w.s.touchdown < 0.8f);

    /* ---- C. RC comes back: stays in RTL until the pilot moves the mode switch ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.rc_ok = 0; run(&w, 4.0f);
    CHECK(w.v.mode == FC_MODE_RTL);
    w.in.rc_ok = 1; run(&w, 1.0f);
    CHECK(w.v.mode == FC_MODE_RTL && !(w.v.failsafe & FC_FS_RC));
    w.in.mode = FC_MODE_ALTHOLD; run(&w, 0.1f);
    w.in.mode = FC_MODE_LOITER;  run(&w, 3.0f);
    SAY("C RC back: mode %s after switch flick, alt %.1f m\n", fc_mode_name(w.v.mode), -w.s.pos.z);
    CHECK(w.v.armed && w.v.mode == FC_MODE_LOITER && -w.s.pos.z > 4.0f);

    /* ---- D1. GNSS loss with RC ok -> AltHold; Loiter/RTL refused until GNSS returns ---- */
    world_init(&w); takeoff(&w);
    w.in.gnss_ok = 0; run(&w, 1.0f);
    CHECK(w.v.mode == FC_MODE_ALTHOLD && (w.v.failsafe & FC_FS_GNSS));
    w.in.mode = FC_MODE_RTL; run(&w, 0.5f);
    CHECK(w.v.mode == FC_MODE_ALTHOLD && w.v.mode_refused == 1);
    float a0 = -w.s.pos.z; run(&w, 5.0f);
    SAY("D1 GNSS loss: mode %s, altitude drift %.2f m in 5 s\n", fc_mode_name(w.v.mode), fabsf(-w.s.pos.z - a0));
    CHECK(fabsf(-w.s.pos.z - a0) < 0.5f);
    w.in.gnss_ok = 1; run(&w, 2.0f);
    w.in.mode = FC_MODE_LOITER; run(&w, 0.5f);
    CHECK(w.v.mode == FC_MODE_LOITER);

    /* ---- D2. RC loss, then GNSS loss too -> Land where it is ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 4.0f);
    w.in.rc_ok = 0; run(&w, 2.0f);
    CHECK(w.v.mode == FC_MODE_RTL);
    w.in.gnss_ok = 0; run(&w, 0.5f);
    CHECK(w.v.mode == FC_MODE_LAND);
    ok = wait_disarm(&w, 60.0f);
    SAY("D2 RC+GNSS loss: LAND, touchdown %.2f m/s, %.1f m from home\n", w.s.touchdown, home_dist(&w));
    CHECK(ok && w.s.touchdown < 0.8f && motors_off(&w));

    /* ---- E. battery: low -> RTL, critical -> Land now, pilot cannot leave Land ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.batt_v = 14.1f; run(&w, 1.0f);
    CHECK(w.v.mode == FC_MODE_LOITER);               /* a short sag must not trigger it */
    run(&w, 1.5f);
    CHECK(w.v.mode == FC_MODE_RTL && (w.v.failsafe & FC_FS_BATT_LOW));
    w.in.batt_v = 13.5f; run(&w, 1.5f);
    CHECK(w.v.mode == FC_MODE_LAND && (w.v.failsafe & FC_FS_BATT_CRIT));
    w.in.mode = FC_MODE_ALTHOLD; run(&w, 0.5f);
    CHECK(w.v.mode == FC_MODE_LAND);
    ok = wait_disarm(&w, 60.0f);
    SAY("E battery: low->RTL, critical->LAND, touchdown %.2f m/s, %.1f m from home\n",
           w.s.touchdown, home_dist(&w));
    CHECK(ok && w.s.touchdown < 0.8f);

    /* ---- E2. vibration landing: a later low battery or RC loss must not turn it into RTL ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.clip_ratio = 1.0f; run(&w, 5.0f);
    CHECK((w.v.failsafe & FC_FS_VIBE) && w.v.mode == FC_MODE_LAND && !w.v.landed);
    w.in.batt_v = 14.1f; run(&w, 2.2f);
    CHECK((w.v.failsafe & FC_FS_BATT_LOW) && !w.v.landed);
    CHECK(w.v.mode == FC_MODE_LAND);

    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.clip_ratio = 1.0f; run(&w, 5.0f);
    CHECK((w.v.failsafe & FC_FS_VIBE) && w.v.mode == FC_MODE_LAND && !w.v.landed);
    w.in.rc_ok = 0; run(&w, 1.0f);
    CHECK((w.v.failsafe & FC_FS_RC) && !w.v.landed);
    CHECK(w.v.mode == FC_MODE_LAND);

    /* ---- E3. critical battery landing, then RC loss: still Land ---- */
    world_init(&w); takeoff(&w); fly_north(&w, 6.0f);
    w.in.batt_v = 13.5f; run(&w, 1.5f);
    CHECK((w.v.failsafe & FC_FS_BATT_CRIT) && w.v.mode == FC_MODE_LAND && !w.v.landed);
    w.in.rc_ok = 0; run(&w, 1.0f);
    CHECK((w.v.failsafe & FC_FS_RC) && !w.v.landed);
    CHECK(w.v.mode == FC_MODE_LAND);

    /* ---- F. Stabilize manual flight, then kill switch ---- */
    world_init(&w); w.in.mode = FC_MODE_STABILIZE;
    run(&w, 1.0f); w.in.arm = 1; run(&w, 0.5f);
    CHECK(w.v.armed && w.o[0] == w.v.idle);          /* armed on the ground: motors idle */
    w.in.throttle = 0.55f; run(&w, 3.0f);
    w.in.roll = 0.5f; run(&w, 1.5f);
    float r, p, y;
    fc_quat_to_euler(w.s.q, &r, &p, &y);
    SAY("F stabilize: alt %.1f m, roll %.1f deg for half stick (15 expected)\n", -w.s.pos.z, r/D2R);
    CHECK(-w.s.pos.z > 0.5f && fabsf(r/D2R - 15.0f) < 2.0f);
    w.in.kill = 1; tick(&w);
    CHECK(!w.v.armed && motors_off(&w));
}

int main(void)
{
    /* every scenario is repeated with different sensor noise: one lucky run proves nothing */
    static const unsigned seeds[] = {2024u, 1u, 7u, 99u, 12345u, 31337u, 555u, 8u, 4096u, 271828u};
    const int n = (int)(sizeof seeds / sizeof seeds[0]);
    for (int k = 0; k < n; k++) {
        int before = fails;
        seed = seeds[k]; quiet = k > 0;
        scenarios();
        if (fails != before) printf("  ^ failed with noise seed %u\n", seeds[k]);
    }
    printf("all scenarios repeated with %d noise seeds\n", n);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
