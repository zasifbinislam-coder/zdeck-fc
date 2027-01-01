/* Failsafe and mode-state corner cases, driven with made-up estimates (no flight simulation). */
#include "../core/fc_vehicle.h"
#include "../core/fc_ekf.h"
#include "../core/fc_imu.h"
#include "../drivers/fc_ms5611.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define DT 0.0025f
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static fc_vehicle v;
static fc_inputs in;
static float o[FC_MAX_MOTORS];

static void run(float s) { for (int i = 0; i < (int)(s / DT); i++) fc_vehicle_update(&v, &in, DT, o); }

static void init(void)
{
    fc_vehicle_init(&v);
    memset(&in, 0, sizeof in);
    in.rc_ok = in.gnss_ok = in.sensors_ok = 1; in.batt_v = 16.0f; in.mode = FC_MODE_LOITER;
    in.q = fc_quat_identity();
    run(0.1f);
}
static void arm(void) { in.arm = 0; in.throttle = 0; run(0.1f); in.arm = 1; run(0.1f); }
static void fly(float alt) { in.throttle = 0.8f; run(0.1f); in.pos.z = -alt; in.throttle = 0.5f; run(0.1f); }
static void lanes(void)
{
    fc_mission_add(&v.mission, 20, 0, 3, 3, 0);
    fc_mission_add(&v.mission, 60, 0, 3, 3, 1);
    fc_mission_add(&v.mission, 60, 4, 3, 3, 0);
}

static void gcs_arm_during_kill_is_dropped(void)
{
    init(); in.kill = 1; v.gcs_arm = 1; run(5); in.kill = 0; run(0.1f);
    CHECK(!v.armed);
}

static void stabilize_landing_is_noticed(void)
{
    init(); in.mode = FC_MODE_STABILIZE; arm(); in.throttle = 0.6f; run(1); in.throttle = 0; run(3);
    CHECK(v.landed);
    in.rc_ok = 0; run(1);
    CHECK(!v.armed);
}

static void low_battery_on_the_ground_blocks_take_off(void)
{
    const float volts[] = {14.0f, 13.0f};
    for (int k = 0; k < 2; k++) {
        init(); arm(); in.batt_v = volts[k]; run(5);
        in.throttle = 0.9f; run(1);
        CHECK(v.landed);
        v.gcs_takeoff = 3; in.throttle = 0.5f; run(1);
        CHECK(v.landed);
    }
}

static void mission_does_not_run_on_into_the_next_flight(void)
{
    init(); lanes(); arm(); fly(3);
    in.mode = FC_MODE_AUTO; run(0.1f); in.pos.x = 20; run(0.1f); in.pos.x = 40; run(0.1f);
    in.kill = 1; run(0.1f); in.kill = 0;
    CHECK(!v.mission.active && v.mission.resume_valid && fabsf(v.mission.r_n - 40) < 0.5f);
    in.pos = (fc_vec3){0, 30, 0}; in.mode = FC_MODE_LOITER; arm(); fly(3);
    in.mode = FC_MODE_AUTO; run(0.1f); in.vel.x = 3; run(0.05f);
    CHECK(v.mission.to_resume && !v.spray_on);       /* back to the break point, spray off */
}

static void fly_here_does_not_survive_a_disarm(void)
{
    init(); arm(); fly(3);
    v.gcs_goto = 1; v.gcs_goto_n = 50; v.gcs_goto_alt = 3; run(0.2f);
    CHECK(v.goto_active);
    in.kill = 1; run(0.1f);
    CHECK(!v.goto_active && !v.takeoff_active);
}

static void auto_needs_a_home(void)
{
    init(); in.gnss_ok = 0; in.mode = FC_MODE_ALTHOLD; in.pos = (fc_vec3){80, 80, 0}; arm(); fly(3);
    in.gnss_ok = 1; in.pos = (fc_vec3){0, 0, -3}; lanes(); in.mode = FC_MODE_AUTO; run(0.1f);
    CHECK(v.mode == FC_MODE_ALTHOLD && v.mode_refused == 1);
}

static void auto_flicked_on_the_ground_leaves_no_break_point(void)
{
    init(); lanes(); arm(); in.throttle = 0.5f; in.mode = FC_MODE_AUTO; run(1);
    in.mode = FC_MODE_LOITER; run(1);
    CHECK(!v.mission.resume_valid && !v.mission.active);
}

static void break_point_on_the_first_leg_is_not_at_ground_height(void)
{
    init(); lanes(); arm(); fly(0.5f); in.pos.z = 0; in.mode = FC_MODE_AUTO; run(0.1f);
    in.pos.z = -1; in.mode = FC_MODE_LOITER; run(0.1f);
    CHECK(v.mission.resume_valid && v.mission.r_alt > 2.9f);
}

static void dry_right_after_resume_keeps_the_rest_of_the_lane(void)
{
    init();
    fc_mission_add(&v.mission, 0, 0, 3, 3, 0);
    fc_mission_add(&v.mission, 100, 0, 3, 3, 1);
    v.mission.resume_valid = 1; v.mission.resume_idx = 1; v.mission.r_n = 30; v.mission.r_alt = 3;
    fc_spray_refill(&v.spray, 5); arm(); fly(3);
    in.pos = (fc_vec3){100, 20, -3}; in.mode = FC_MODE_AUTO; run(0.1f);
    in.pos = (fc_vec3){30, 1.0f, -3}; run(0.1f);          /* arrive at the break point as a flight would */
    in.pos = (fc_vec3){30, 0, -3}; run(0.1f); in.vel.x = 3;
    for (int i = 0; i < 4000 && v.mode == FC_MODE_AUTO; i++) { in.pos.x += 3 * DT; run(DT); }
    run(0.02f);
    CHECK((v.failsafe & FC_FS_TANK) && fabsf(v.mission.r_n - 30) < 1.0f);
}

static void route_leads_out_of_a_no_fly_area_first(void)
{
    static fc_fence f;
    fc_fence_init(&f); f.enable = FC_FENCE_POLY;
    const float p[4][2] = {{-10,-50},{100,-50},{100,50},{-10,50}}, h[4][2] = {{20,-5},{30,-5},{30,5},{20,5}};
    for (int i = 0; i < 4; i++) fc_poly_add(&f.incl, p[i][0], p[i][1]);
    f.n_excl = 2;
    for (int i = 0; i < 4; i++) {
        fc_poly_add(&f.excl[0], h[i][0], h[i][1]);
        fc_poly_add(&f.excl[1], h[i][0] + 30, h[i][1]);
    }
    fc_pt out[12];
    int n = fc_fence_route(&f, (fc_pt){55, 0}, (fc_pt){0, 0}, out, 12);
    CHECK(n >= 3);
    const fc_region r = {&f.incl, f.excl, f.n_excl};
    for (int i = 0; i < n; i++) CHECK(fc_region_inside(&r, out[i]));
    for (int i = 1; i < n; i++) CHECK(fc_region_seg_ok(&r, out[i - 1], out[i]));
}

static const fc_vec3 ZERO = {0, 0, 0}, REST = {0, 0, -9.80665f};

static void a_bad_number_does_not_poison_the_filter(void)
{
    static fc_ekf e;
    fc_ekf_init(&e, fc_quat_identity(), ZERO, ZERO, ZERO);
    for (int i = 0; i < 800; i++) { fc_ekf_predict(&e, ZERO, REST, DT); fc_ekf_fuse_baro(&e, 0, 0.3f); }
    CHECK(!fc_ekf_fuse_baro(&e, NAN, 0.3f));
    CHECK(!fc_ekf_fuse_yaw(&e, NAN, 0.1f));
    const fc_vec3 v = {NAN, 0, 0};
    CHECK(!fc_ekf_fuse_gnss(&e, v, 0, 0, 0.1f, 0.1f));     /* first fix: takes values as they are */
    CHECK(!fc_ekf_fuse_gnss(&e, ZERO, INFINITY, 0, 0.1f, 0.1f));
    CHECK(isfinite(e.pos.z) && isfinite(e.vel.x) && isfinite(e.q.w));
}

static void first_heading_is_taken_as_it_is(void)
{
    static fc_ekf e;
    fc_ekf_init(&e, fc_quat_identity(), ZERO, ZERO, ZERO);
    fc_ekf_predict(&e, ZERO, REST, DT);
    CHECK(fc_ekf_fuse_yaw(&e, 2.8f, 0.05f));
    float r, p, y; fc_quat_to_euler(e.q, &r, &p, &y);
    CHECK(fabsf(y - 2.8f) < 0.01f);
}

static void an_empty_imu_read_is_reported(void)
{
    static fc_imu m;
    fc_imu_init(&m, 2000, 80, 20, 0);
    fc_vec3 g, a = {12345, 12345, 12345};
    m.clip_ratio = 0.9f;
    CHECK(fc_imu_read(&m, &g, &a) == 0 && a.x == 0 && a.y == 0 && a.z == 0 && m.clip_ratio == 0);
    fc_imu_push(&m, ZERO, REST);
    CHECK(fc_imu_read(&m, &g, &a) == 1);
}

static uint32_t baro_raw;
static int baro_xfer(void *c, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    (void)c;
    if (rx && len >= 4 && tx[0] == 0) { rx[1] = baro_raw >> 16; rx[2] = baro_raw >> 8; rx[3] = baro_raw; }
    return 0;
}
static uint32_t baro_now;
static uint32_t baro_time(void *c) { (void)c; return baro_now += 20000; }
static void baro_delay(void *c, uint32_t us) { (void)c; (void)us; }

static void an_impossible_pressure_is_dropped(void)
{
    static const fc_spi_dev dev = {0, baro_xfer, baro_delay, baro_time};
    const uint32_t raw[] = {1000, 0xFFFFFF};
    for (int k = 0; k < 2; k++) {
        fc_ms5611 s; memset(&s, 0, sizeof s);
        const uint16_t c[8] = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
        memcpy(s.C, c, sizeof c); s.dev = &dev; s.temp_every = 10;
        s.state = 1; s.have_d2 = 1; s.D2 = 8569150; baro_raw = raw[k];
        CHECK(fc_ms5611_update(&s) == 0 && s.errors == 1 && s.samples == 0);
    }
}

static void saturating_does_not_wind_or_drain_the_integrators(void)
{
    fc_pos_ctrl c; fc_pos_init(&c); c.ve.integ = 1.5f;
    for (int i = 0; i < 400; i++) fc_pos_update_vel(&c, 5, 0, ZERO, 0, DT);
    CHECK(fabsf(c.ve.integ - 1.5f) < 0.01f && c.vn.integ < 0.05f);
    fc_pos_init(&c);
    for (int i = 0; i < 400; i++) fc_pos_update_vel(&c, 20, 0, ZERO, 0, DT);   /* one axis only */
    CHECK(c.vn.integ < 0.05f);
}

int main(void)
{
    a_bad_number_does_not_poison_the_filter();
    first_heading_is_taken_as_it_is();
    an_empty_imu_read_is_reported();
    an_impossible_pressure_is_dropped();
    saturating_does_not_wind_or_drain_the_integrators();
    gcs_arm_during_kill_is_dropped();
    stabilize_landing_is_noticed();
    low_battery_on_the_ground_blocks_take_off();
    mission_does_not_run_on_into_the_next_flight();
    fly_here_does_not_survive_a_disarm();
    auto_needs_a_home();
    auto_flicked_on_the_ground_leaves_no_break_point();
    break_point_on_the_first_leg_is_not_at_ground_height();
    dry_right_after_resume_keeps_the_rest_of_the_lane();
    route_leads_out_of_a_no_fly_area_first();
    printf(fails ? "FAILED (%d)\n" : "failsafe : corner cases ALL PASS\n", fails);
    return fails != 0;
}
