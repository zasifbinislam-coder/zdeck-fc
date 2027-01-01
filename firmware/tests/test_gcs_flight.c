/* Missions flown from the ground station, every order sent as a MAVLink message:
 * pause and resume, fly here, orbits, photo surveys, and where a mission ends (home, Land, or hover). */
#include "harness.h"
#include "../link/fc_gcs.h"
#include <stdlib.h>
#include <string.h>

#ifndef MAV_CMD_DO_PAUSE_CONTINUE
#define MAV_CMD_DO_PAUSE_CONTINUE 193
#endif

static world w;
static fc_gcs g;
static fc_mav_tx gcs = {255, 190, 0};
static int cmd_ack, mis_ack, n_items;                     /* last answers, -1 none */
static mav_mission_item got;                              /* last item downloaded */

static void on_send(void *ctx, const uint8_t *b, int n)
{
    (void)ctx;
    fc_mav_rx r; fc_mav_rx_init(&r);
    for (int i = 0; i < n; i++) {
        if (!fc_mav_parse(&r, b[i])) continue;
        if (r.msgid == MAV_ID_COMMAND_ACK) cmd_ack = r.payload[2];
        if (r.msgid == MAV_ID_MISSION_ACK) mis_ack = r.payload[2];
        if (r.msgid == MAV_ID_MISSION_COUNT) n_items = r.payload[0] | r.payload[1] << 8;
        if (r.msgid == MAV_ID_MISSION_ITEM_INT) mav_dec_mission_item(r.payload, &got);
    }
}

/* every photo: where, and which way the nose pointed */
static struct { float n, e, yaw, t; } shot[200];
static int n_shot, cam_was;
static float pulse, pulse_min;
static void watch_camera(void)
{
    if (w.v.cam && !cam_was && n_shot < 200) {
        float a, b;
        shot[n_shot].n = w.s.pos.x; shot[n_shot].e = w.s.pos.y; shot[n_shot].t = w.t;
        fc_quat_to_euler(w.s.q, &a, &b, &shot[n_shot].yaw);
        n_shot++; pulse = 0;
    }
    if (w.v.cam) pulse += DT;
    if (!w.v.cam && cam_was) pulse_min = fminf(pulse_min, pulse);
    cam_was = w.v.cam;
}

static void fly(float secs)
{
    static fc_gcs_sensors sn;
    for (int n = (int)(secs / DT); n > 0; n--) {
        w.in.throttle = w.v.armed ? 0.5f : 0.0f;
        tick(&w);
        watch_camera();
        sn.time_us = T_US(&w); sn.batt_a = -1;
        fc_gcs_update(&g, &w.v, &w.in, &sn, DT);
    }
}

static void tell(uint32_t id, const uint8_t *pl, int len)
{
    uint8_t f[FC_MAV_FRAME_MAX];
    int n = fc_mav_pack(&gcs, id, pl, len, f);
    fc_gcs_receive(&g, &w.v, &w.in, f, n);
}

static int command(int cmd, float p1, float p7)
{
    uint8_t pl[33]; memset(pl, 0, sizeof pl);
    float loiter = FC_MODE_LOITER;
    if (cmd == MAV_CMD_DO_SET_MODE) memcpy(pl + 4, &loiter, 4);          /* the only mode asked for here */
    memcpy(pl, &p1, 4); memcpy(pl + 24, &p7, 4);
    pl[28] = (uint8_t)cmd; pl[29] = (uint8_t)(cmd >> 8); pl[30] = 1; pl[31] = 1;
    cmd_ack = -1;
    tell(MAV_ID_COMMAND_LONG, pl, sizeof pl);
    fly(0.05f);
    return cmd_ack;
}

static mav_mission_item item(int cmd, float n, float e, float alt)
{
    mav_mission_item it; memset(&it, 0, sizeof it);
    double lat, lon, h;
    it.command = (uint16_t)cmd; it.frame = cmd == MAV_CMD_DO_CHANGE_SPEED || cmd == MAV_CMD_NAV_RETURN_TO_LAUNCH ? 2 : 3;
    if (cmd == MAV_CMD_DO_CHANGE_SPEED) { it.p1 = 1; it.p2 = 4; }
    if (cmd == MAV_CMD_NAV_WAYPOINT || cmd == MAV_CMD_NAV_LAND || cmd == 17 || cmd == 201 || cmd == 195) {
        fc_geo_from_ned(&g.origin, n, e, 0, &lat, &lon, &h);
        it.x = (int32_t)lround(lat * 1e7); it.y = (int32_t)lround(lon * 1e7);
    }
    it.z = alt;
    return it;
}

static int upload(mav_mission_item *it, int n)
{
    uint8_t pl[40];
    mav_mission_count c = {(uint16_t)n, 1, 1, MAV_MISSION_TYPE_MISSION};
    mis_ack = -1;
    tell(MAV_ID_MISSION_COUNT, pl, mav_enc_mission_count(&c, pl));
    for (int i = 0; i < n; i++) {
        it[i].seq = (uint16_t)i; it[i].tsys = 1; it[i].tcomp = 1; it[i].autocontinue = 1;
        tell(MAV_ID_MISSION_ITEM_INT, pl, mav_enc_mission_item(&it[i], pl));
    }
    return mis_ack;
}

static void start(void)
{
    world_init(&w, 2.5f);
    fc_gcs_init(&g, &w.v, 1, on_send, 0);
    fc_gcs_set_origin(&g, 23.8580, 90.2667, 12.0);
    fly(1.0f);
}

/* arm and climb to alt; the mission starts at 85 % of it, as our ground station does */
static void launch(float alt)
{
    CHECK(command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 0) == MAV_RESULT_ACCEPTED);
    CHECK(command(MAV_CMD_NAV_TAKEOFF, 0, alt) == MAV_RESULT_ACCEPTED);
    for (int n = 0; n < 200 && -w.s.pos.z < 0.85f * alt; n++) fly(0.1f);
    CHECK(-w.s.pos.z >= 0.85f * alt);
}

static int until_disarmed(float secs)
{
    for (float t = 0; t < secs && w.v.armed; t += 0.1f) fly(0.1f);
    return !w.v.armed;
}

static float speed(void) { return sqrtf(w.s.vel.x*w.s.vel.x + w.s.vel.y*w.s.vel.y); }
static float dist(float n, float e) { return hypotf(w.s.pos.x - n, w.s.pos.y - e); }

/* numbers that would poison the controllers are refused at the door */
static void bad_values_refused(void)
{
    const float alts[] = {NAN, INFINITY, -50.0f, 0.0f, 100000.0f};
    for (int k = 0; k < 5; k++) {
        start();
        mav_mission_item m[] = { item(MAV_CMD_NAV_WAYPOINT, 20, 0, alts[k]) };
        CHECK(upload(m, 1) != MAV_MISSION_ACCEPTED && w.v.mission.count == 0);
    }
    const float speeds[] = {INFINITY, 1000.0f};
    for (int k = 0; k < 2; k++) {
        start();
        mav_mission_item m[] = { item(MAV_CMD_DO_CHANGE_SPEED, 0, 0, 0), item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8) };
        m[0].p2 = speeds[k];
        CHECK(upload(m, 2) == MAV_MISSION_ACCEPTED && w.v.mission.wp[0].speed <= 15.0f);
    }
    start();
    CHECK(command(MAV_CMD_USER_1, 100.0f, 0) == MAV_RESULT_DENIED);
    CHECK(command(MAV_CMD_USER_1, INFINITY, 0) == MAV_RESULT_DENIED);
    CHECK(command(MAV_CMD_USER_1, 4.0f, 100000.0f) != MAV_RESULT_ACCEPTED);
}

static void pause_resume(void)
{
    start();
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_DENIED);     /* on the ground */
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_DENIED);
    CHECK(!w.v.armed);
    mav_mission_item m[] = { item(MAV_CMD_DO_CHANGE_SPEED, 0, 0, 0), item(MAV_CMD_NAV_WAYPOINT, 5, 0, 4),
                             item(MAV_CMD_NAV_WAYPOINT, 45, 0, 4), item(MAV_CMD_NAV_WAYPOINT, 45, 10, 4),
                             item(MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0) };
    CHECK(upload(m, 5) == MAV_MISSION_ACCEPTED);
    launch(10);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_DENIED);     /* nothing was paused */
    CHECK(w.v.mode == FC_MODE_LOITER);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    for (int n = 0; n < 600 && w.s.pos.x < 20; n++) fly(0.1f);
    CHECK(w.s.pos.x >= 20 && w.v.mission.idx == 1);

    /* mid-leg, much lower than the take-off height: stops and stays, does not climb back to 10 m */
    float n0 = w.s.pos.x, alt0 = -w.s.pos.z;
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_ACCEPTED);
    CHECK(w.v.mode == FC_MODE_LOITER);
    fly(10.0f);
    float drift = dist(n0, 0), dalt = -w.s.pos.z - alt0;
    CHECK(speed() < 0.3f && drift < 3.0f && fabsf(dalt) < 0.7f);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_ACCEPTED);   /* twice is harmless */

    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_ACCEPTED);
    CHECK(w.v.mode == FC_MODE_AUTO && w.v.mission.idx == 1);                  /* same leg, not from the start */
    float back = w.s.pos.x;
    for (int n = 0; n < 300 && w.v.mission.idx == 1; n++) { fly(0.1f); back = fminf(back, w.s.pos.x); }
    CHECK(back > n0 - 1.5f);
    CHECK(until_disarmed(120) && w.v.mission.done && home_dist(&w) < 1.0f);
    printf("pause     : mid-leg at %.1f m height: held %.2f m from the spot, height %+.2f m; resumed the same leg, finished, home\n",
           alt0, drift, dalt);
}

static void pause_in_climb(void)
{
    start();
    CHECK(command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 0) == MAV_RESULT_ACCEPTED);
    CHECK(command(MAV_CMD_NAV_TAKEOFF, 0, 20) == MAV_RESULT_ACCEPTED);
    for (int n = 0; n < 200 && -w.s.pos.z < 5; n++) fly(0.1f);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_ACCEPTED);
    fly(10.0f);
    CHECK(-w.s.pos.z > 4.0f && -w.s.pos.z < 8.0f);
    printf("climb     : take-off to 20 m paused at 5 m, holds at %.1f m\n", -w.s.pos.z);
}

/* the critical failsafes only allow Land: Pause must not get round that */
static void pause_refused_in_failsafe(void)
{
    start(); launch(10); fly(2.0f);
    w.in.batt_v = w.v.batt_crit_v - 0.5f; fly(1.5f);
    CHECK(w.v.mode == FC_MODE_LAND);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_DENIED && w.v.mode == FC_MODE_LAND);
}

static void land_end(void)
{
    /* Land at the last waypoint, as our ground station's "Land" end sends it */
    start();
    mav_mission_item m[] = { item(MAV_CMD_NAV_TAKEOFF, 0, 0, 8), item(MAV_CMD_DO_CHANGE_SPEED, 0, 0, 0),
                             item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8), item(MAV_CMD_NAV_WAYPOINT, 20, 15, 8),
                             item(MAV_CMD_NAV_LAND, 20, 15, 0) };
    CHECK(upload(m, 5) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    CHECK(until_disarmed(120) && w.v.mission.done);
    float d1 = dist(20, 15);
    CHECK(d1 < 1.0f && w.s.touchdown < 0.8f);

    /* Land somewhere else: flies there first, at the height of the last waypoint */
    start();
    mav_mission_item k[] = { item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8), item(MAV_CMD_NAV_LAND, 5, 20, 0) };
    CHECK(upload(k, 2) == MAV_MISSION_ACCEPTED);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    CHECK(until_disarmed(120));
    float d2 = dist(5, 20);
    CHECK(d2 < 1.0f);

    /* Land without a position: where the last waypoint is */
    start();
    mav_mission_item z[] = { item(MAV_CMD_NAV_WAYPOINT, 15, 5, 8), item(MAV_CMD_NAV_LAND, 0, 0, 0) };
    z[1].x = z[1].y = 0;
    CHECK(upload(z, 2) == MAV_MISSION_ACCEPTED && w.v.mission.count == 1);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    CHECK(until_disarmed(120));
    float d3 = dist(15, 5);
    CHECK(d3 < 1.0f);
    printf("land end  : %.2f m from the last waypoint, %.2f m from a separate landing point, %.2f m without a position\n", d1, d2, d3);

    /* the ground station can read it back */
    uint8_t pl[8] = {1, 1, 0}; n_items = 0;
    tell(MAV_ID_MISSION_REQUEST_LIST, pl, 3);
    mav_mission_request q = {(uint16_t)(n_items - 1), 1, 1, 0};
    tell(MAV_ID_MISSION_REQUEST_INT, pl, mav_enc_mission_request_int(&q, pl));
    CHECK(got.command == MAV_CMD_NAV_LAND && abs(got.x - z[0].x) <= 2 && abs(got.y - z[0].y) <= 2);

    /* a later mission without Land goes home again; flying on after Land is refused */
    mav_mission_item r[] = { item(MAV_CMD_NAV_WAYPOINT, 15, 5, 8), item(MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0) };
    mav_mission_item b[] = { item(MAV_CMD_NAV_WAYPOINT, 15, 5, 8), item(MAV_CMD_NAV_LAND, 15, 5, 0), item(MAV_CMD_NAV_WAYPOINT, 0, 5, 8) };
    start();
    CHECK(upload(z, 2) == MAV_MISSION_ACCEPTED);
    CHECK(upload(b, 3) == MAV_MISSION_UNSUPPORTED);
    CHECK(upload(r, 2) == MAV_MISSION_ACCEPTED);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    CHECK(until_disarmed(120) && home_dist(&w) < 1.0f);
}

/* COMMAND_INT DO_REPOSITION, as "Fly here" sends it */
static int go_to_f(float n, float e, float alt, int frame)
{
    uint8_t pl[35]; memset(pl, 0, sizeof pl);
    float p[4] = {-1, 1, 0, NAN};
    double lat, lon, h;
    fc_geo_from_ned(&g.origin, n, e, 0, &lat, &lon, &h);
    int32_t x = (int32_t)lround(lat * 1e7), y = (int32_t)lround(lon * 1e7);
    memcpy(pl, p, 16); memcpy(pl + 16, &x, 4); memcpy(pl + 20, &y, 4); memcpy(pl + 24, &alt, 4);
    pl[28] = 192; pl[30] = 1; pl[31] = 1; pl[32] = (uint8_t)frame;
    cmd_ack = -1;
    tell(75, pl, sizeof pl);
    fly(0.05f);
    return cmd_ack;
}
static int go_to(float n, float e, float alt) { return go_to_f(n, e, alt, 6); }

static void fly_here(void)
{
    start();
    CHECK(go_to(10, 10, 8) == MAV_RESULT_DENIED && !w.v.armed);               /* on the ground */
    launch(8); fly(3.0f);

    /* there, at the new height, and stays */
    CHECK(go_to(30, 20, 12) == MAV_RESULT_ACCEPTED && w.v.mode == FC_MODE_LOITER);
    float vmax = 0, off = 0;
    for (int k = 0; k < 200; k++) {
        fly(0.1f); vmax = fmaxf(vmax, speed());
        off = fmaxf(off, fabsf(-w.s.pos.x*20 + w.s.pos.y*30) / hypotf(30, 20));   /* from the straight line */
    }
    float d1 = dist(30, 20), h1 = -w.s.pos.z;
    CHECK(d1 < 0.5f && fabsf(h1 - 12) < 0.5f && speed() < 0.3f);
    CHECK(vmax < 1.2f * w.v.pos.max_speed && off < 1.5f);
    CHECK(go_to(30, 20, 6) == MAV_RESULT_ACCEPTED); fly(15.0f);               /* height only, down */
    CHECK(fabsf(-w.s.pos.z - 6) < 0.5f && w.v.armed && !w.v.landed);

    /* a new target on the way replaces the old one (follow me) */
    CHECK(go_to(-20, 20, 6) == MAV_RESULT_ACCEPTED); fly(3.0f);
    CHECK(go_to(10, 0, 6) == MAV_RESULT_ACCEPTED); fly(20.0f);
    CHECK(dist(10, 0) < 0.5f);

    /* Pause, and choosing Loiter again, stop it on the way */
    for (int k = 0; k < 2; k++) {
        CHECK(go_to(k ? 10 : 50, 0, 6) == MAV_RESULT_ACCEPTED); fly(4.0f);
        fc_vec3 at = w.s.pos;
        CHECK(speed() > 1.0f);
        CHECK(command(k ? MAV_CMD_DO_SET_MODE : MAV_CMD_DO_PAUSE_CONTINUE, k ? 1 : 0, 0) == MAV_RESULT_ACCEPTED);
        fly(8.0f);
        CHECK(dist(at.x, at.y) < 3.0f && speed() < 0.3f);
    }

    /* the pilot's stick takes over, for good */
    CHECK(go_to(80, 0, 6) == MAV_RESULT_ACCEPTED); fly(3.0f);
    fc_vec3 at = w.s.pos;                             /* half stick to the right for 1 s = 2.5 m east of here */
    w.in.roll = 0.5f; fly(1.0f); w.in.roll = 0; fly(10.0f);
    float d2 = dist(at.x, at.y + 2.5f);
    CHECK(d2 < 0.7f && speed() < 0.3f);
    printf("fly here  : %.2f m from the point, height %.1f of 12 m, max %.1f m/s, %.1f m off the line; pause stops it; after the stick %.2f m from where the pilot put it\n", d1, h1, vmax, off, d2);
}

static void fly_here_refused(void)
{
    start(); launch(8); fly(3.0f);
    fc_vec3 at = w.s.pos;
    CHECK(go_to(5000, 0, 8) == MAV_RESULT_DENIED);                            /* too far: a wrong tap */
    CHECK(go_to(10, 0, 0) == MAV_RESULT_DENIED);                              /* into the ground */
    CHECK(go_to(10, 0, 150) == MAV_RESULT_DENIED);
    CHECK(go_to_f(10, 0, 30, 5) == MAV_RESULT_UNSUPPORTED);                   /* above sea level */
    CHECK(go_to_f(10, 0, 8, 11) == MAV_RESULT_UNSUPPORTED);                   /* above terrain */
    /* fence: outside, through a no-fly area, over the ceiling */
    w.v.fence.enable = FC_FENCE_ALT | FC_FENCE_POLY | FC_FENCE_RADIUS;
    w.v.fence.radius = 60; w.v.fence.max_alt = 25;
    fc_poly *x = &w.v.fence.excl[0]; x->n = 0; w.v.fence.n_excl = 1;
    fc_poly_add(x, 10, -4); fc_poly_add(x, 16, -4); fc_poly_add(x, 16, 4); fc_poly_add(x, 10, 4);
    CHECK(go_to(70, 0, 8) == MAV_RESULT_DENIED);
    CHECK(go_to(30, 0, 8) == MAV_RESULT_DENIED);
    CHECK(go_to(0, 20, 30) == MAV_RESULT_DENIED);
    fly(5.0f);
    CHECK(dist(at.x, at.y) < 0.5f && w.v.mode == FC_MODE_LOITER);
    CHECK(go_to(0, 20, 8) == MAV_RESULT_ACCEPTED); fly(12.0f);
    CHECK(dist(0, 20) < 0.5f && !w.v.failsafe);

    /* lost RC still goes home; the critical landing cannot be left */
    CHECK(go_to(0, 45, 8) == MAV_RESULT_ACCEPTED); fly(1.0f);
    w.in.rc_ok = 0; fly(1.0f);
    CHECK(w.v.mode == FC_MODE_RTL);
    w.in.rc_ok = 1; w.in.batt_v = w.v.batt_crit_v - 0.5f; fly(1.5f);
    CHECK(w.v.mode == FC_MODE_LAND);
    CHECK(go_to(0, 20, 8) == MAV_RESULT_DENIED && w.v.mode == FC_MODE_LAND);
}

/* tapping the map during a mission interrupts it; Resume goes back and finishes it */
static void fly_here_in_mission(void)
{
    start();
    mav_mission_item m[] = { item(MAV_CMD_NAV_WAYPOINT, 40, 0, 8), item(MAV_CMD_NAV_WAYPOINT, 40, 10, 8) };
    CHECK(upload(m, 2) == MAV_MISSION_ACCEPTED);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    for (int n = 0; n < 300 && w.s.pos.x < 15; n++) fly(0.1f);
    CHECK(go_to(15, -15, 8) == MAV_RESULT_ACCEPTED && w.v.mode == FC_MODE_LOITER); fly(12.0f);
    CHECK(dist(15, -15) < 0.5f);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_ACCEPTED && w.v.mode == FC_MODE_AUTO);
    CHECK(until_disarmed(120) && w.v.mission.done && home_dist(&w) < 1.0f);
}

/* the items "Easy orbit" sends: speed, ROI, ring points about 8 m apart, ROI cleared, end */
#define ORB_N 0.0f
#define ORB_E 35.0f
static int orbit_items(mav_mission_item *m, float radius, int laps, float speed, int end_cmd)
{
    int k = 0, n = (int)lroundf(2*3.14159265f*radius / 8);
    n = n < 8 ? 8 : (n > 36 ? 36 : n);
    m[k++] = item(MAV_CMD_NAV_TAKEOFF, 0, 0, 8);
    m[k] = item(MAV_CMD_DO_CHANGE_SPEED, 0, 0, 0); m[k++].p2 = speed;
    m[k++] = item(201, ORB_N, ORB_E, 0);
    for (int i = 0; i <= n*laps; i++) {
        float a = 2*3.14159265f*(float)i/(float)n;
        m[k++] = item(MAV_CMD_NAV_WAYPOINT, ORB_N + radius*cosf(a), ORB_E + radius*sinf(a), 8);
    }
    m[k] = item(201, 0, 0, 0); m[k].x = m[k].y = 0; m[k++].frame = 2;
    if (end_cmd == MAV_CMD_NAV_RETURN_TO_LAUNCH) m[k++] = item(end_cmd, 0, 0, 0);
    else m[k++] = item(end_cmd, ORB_N + radius, ORB_E, 8);
    return k;
}

static float aim_error(void)                              /* deg between the nose and the centre */
{
    float ro, pi, ya;
    fc_quat_to_euler(w.s.q, &ro, &pi, &ya);
    float d = ya - atan2f(ORB_E - w.s.pos.y, ORB_N - w.s.pos.x);
    return fabsf(atan2f(sinf(d), cosf(d))) / D2R;
}

static void orbit(float radius, float speed_sp, int laps)
{
    static mav_mission_item m[100];
    start();
    int n = orbit_items(m, radius, laps, speed_sp, MAV_CMD_NAV_RETURN_TO_LAUNCH);
    CHECK(upload(m, n) == MAV_MISSION_ACCEPTED);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    for (int k = 0; k < 600 && w.v.mission.idx < 2; k++) fly(0.1f);
    CHECK(w.v.mission.idx == 2);
    float rmin = 1e9f, rmax = 0, vmin = 1e9f, aim = 0, swept = 0, t = 0;
    float last = atan2f(w.s.pos.y - ORB_E, w.s.pos.x - ORB_N);
    int paused = 0;
    while (w.v.mode == FC_MODE_AUTO && w.v.mission.idx < w.v.mission.count - 1 && t < 200) {
        fly(0.1f); t += 0.1f;
        float rr = dist(ORB_N, ORB_E), a = atan2f(w.s.pos.y - ORB_E, w.s.pos.x - ORB_N), da = a - last;
        swept += atan2f(sinf(da), cosf(da)); last = a;
        rmin = fminf(rmin, rr); rmax = fmaxf(rmax, rr); vmin = fminf(vmin, speed()); aim = fmaxf(aim, aim_error());
        if (laps > 1 && !paused && swept > 4) {           /* pause and resume on the ring */
            paused = 1;
            CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_ACCEPTED); fly(5.0f);
            CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_ACCEPTED);
            for (int k = 0; k < 100 && speed() < 1.0f; k++) fly(0.1f);
            fly(2.0f);
            last = atan2f(w.s.pos.y - ORB_E, w.s.pos.x - ORB_N);
        }
    }
    printf("orbit     : %.0f m at %.0f m/s, %d lap(s): radius %.1f..%.1f m, never slower than %.1f m/s, nose within %.0f deg of the centre\n",
           radius, speed_sp, laps, rmin, rmax, vmin, aim);
    CHECK(rmin > 0.85f*radius - 0.5f && rmax < 1.1f*radius + 0.5f);
    CHECK(vmin > 1.0f && aim < 20.0f);
    CHECK(swept > 6.28f*(float)laps - 2.6f);
    CHECK(until_disarmed(120) && w.v.mission.done && home_dist(&w) < 1.0f);

    /* read back: the ROI is there, and sending the same items again is accepted */
    uint8_t pl[8] = {1, 1, 0}; n_items = 0;
    tell(MAV_ID_MISSION_REQUEST_LIST, pl, 3);
    static mav_mission_item back[120];
    int cnt = n_items, roi = 0;
    for (int i = 0; i < cnt && i < 120; i++) {
        mav_mission_request q = {(uint16_t)i, 1, 1, 0};
        tell(MAV_ID_MISSION_REQUEST_INT, pl, mav_enc_mission_request_int(&q, pl));
        back[i] = got;
        if (got.command == 201 && abs(got.x - m[2].x) <= 2 && abs(got.y - m[2].y) <= 2) roi++;
    }
    CHECK(roi == 1 && upload(back, cnt) == MAV_MISSION_ACCEPTED);
}

/* the ROI turns the nose only where it applies, and only for the legs after it */
static void roi_details(void)
{
    start();
    mav_mission_item m[] = { item(MAV_CMD_NAV_WAYPOINT, 15, 0, 8), item(195, ORB_N, ORB_E, 0), item(MAV_CMD_NAV_WAYPOINT, 30, 0, 8),
                             item(197, 0, 0, 0), item(MAV_CMD_NAV_WAYPOINT, 30, 60, 8) };
    CHECK(upload(m, 5) == MAV_MISSION_ACCEPTED && w.v.mission.count == 3);
    launch(8);
    float yaw0, yaw1, yaw2, a, b;
    fc_quat_to_euler(w.s.q, &a, &b, &yaw0);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    for (int k = 0; k < 300 && w.v.mission.idx < 1; k++) fly(0.1f);
    fc_quat_to_euler(w.s.q, &a, &b, &yaw1);
    CHECK(fabsf(yaw1 - yaw0) < 0.15f);
    for (int k = 0; k < 300 && w.v.mission.idx < 2; k++) fly(0.1f);
    CHECK(aim_error() < 10.0f);
    fc_quat_to_euler(w.s.q, &a, &b, &yaw1);
    fly(6.0f); fc_quat_to_euler(w.s.q, &a, &b, &yaw2);
    CHECK(fabsf(yaw2 - yaw1) < 0.15f);
    static mav_mission_item many[24];
    for (int i = 0; i < 12; i++) { many[2*i] = item(201, 5 + (float)i, 9, 0); many[2*i + 1] = item(MAV_CMD_NAV_WAYPOINT, 5 + (float)i, 0, 8); }
    start();
    CHECK(upload(many, 24) == MAV_MISSION_NO_SPACE);                          /* more points than it can hold: said, not dropped */
}

static void hover_end(void)
{
    start();
    mav_mission_item m[] = { item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8), item(MAV_CMD_NAV_WAYPOINT, 20, 15, 8), item(17, 20, 15, 8) };
    CHECK(upload(m, 3) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    fly(60.0f);
    float d = dist(20, 15), h = -w.s.pos.z;
    CHECK(w.v.armed && w.v.mode == FC_MODE_LOITER && w.v.mission.done && d < 0.7f && fabsf(h - 8) < 0.7f && speed() < 0.3f);
    CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_DENIED);     /* finished: nothing to resume */
    w.in.batt_v = w.v.batt_low_v - 0.2f; fly(3.0f);
    CHECK(w.v.mode == FC_MODE_RTL);                                           /* it does not hover until it falls */
    CHECK(until_disarmed(120) && home_dist(&w) < 1.0f);
    printf("hover end : %.2f m from the last waypoint at %.1f m, home on low battery\n", d, h);

    uint8_t pl[8] = {1, 1, 0}; n_items = 0;
    tell(MAV_ID_MISSION_REQUEST_LIST, pl, 3);
    mav_mission_request q = {(uint16_t)(n_items - 1), 1, 1, 0};
    tell(MAV_ID_MISSION_REQUEST_INT, pl, mav_enc_mission_request_int(&q, pl));
    CHECK(got.command == 17 && abs(got.x - m[2].x) <= 2 && abs(got.y - m[2].y) <= 2 && got.z == 8);

    /* somewhere else and higher: goes there first. Flying on after an endless hover is refused */
    start();
    mav_mission_item k[] = { item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8), item(17, 5, 20, 12) };
    mav_mission_item b[] = { item(MAV_CMD_NAV_WAYPOINT, 20, 0, 8), item(17, 5, 20, 12), item(MAV_CMD_NAV_WAYPOINT, 0, 0, 8) };
    CHECK(upload(b, 3) == MAV_MISSION_UNSUPPORTED);
    CHECK(upload(k, 2) == MAV_MISSION_ACCEPTED);
    launch(8);
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    fly(40.0f);
    CHECK(w.v.mode == FC_MODE_LOITER && dist(5, 20) < 0.7f && fabsf(-w.s.pos.z - 12) < 0.7f);
}

static mav_mission_item cam_item(float d)
{
    mav_mission_item it; memset(&it, 0, sizeof it);
    it.command = 206; it.frame = 2; it.p1 = d; it.p3 = d > 0;
    return it;
}

/* "Easy area" with photos: each line is start, camera on, end, camera off. Lines run east, so the
 * nose (north at take-off) has to turn; line 2 is flown back west. */
static void photo_survey(int with_pause)
{
    const float D = 4.0f, LEN = 42.0f, GAP = 6.0f;
    static mav_mission_item m[20];
    int k = 0;
    start();
    m[k++] = item(MAV_CMD_NAV_TAKEOFF, 0, 0, 10);
    m[k++] = item(MAV_CMD_DO_CHANGE_SPEED, 0, 0, 0);
    for (int i = 0; i < 3; i++) {
        float n = 10 + GAP*(float)i, e0 = i % 2 ? 5 + LEN : 5, e1 = i % 2 ? 5 : 5 + LEN;
        m[k++] = item(MAV_CMD_NAV_WAYPOINT, n, e0, 10); m[k++] = cam_item(D);
        m[k++] = item(MAV_CMD_NAV_WAYPOINT, n, e1, 10); m[k++] = cam_item(0);
    }
    m[k++] = item(MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0);
    CHECK(upload(m, k) == MAV_MISSION_ACCEPTED && w.v.mission.count == 6);
    launch(10);
    n_shot = 0; pulse_min = 1e9f; cam_was = 0;
    CHECK(command(MAV_CMD_MISSION_START, 0, 0) == MAV_RESULT_ACCEPTED);
    if (with_pause) {
        for (int j = 0; j < 600 && !(w.v.mission.idx == 1 && w.s.pos.y > 25); j++) fly(0.1f);
        CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 0, 0) == MAV_RESULT_ACCEPTED);
        fly(0.2f);
        int before = n_shot; fly(8.0f);
        CHECK(n_shot == before && !w.v.cam);                                  /* none while hovering */
        CHECK(command(MAV_CMD_DO_PAUSE_CONTINUE, 1, 0) == MAV_RESULT_ACCEPTED);
    }
    CHECK(until_disarmed(200) && w.v.mission.done && !w.v.cam);
    int per[3] = {0}, stray = 0;
    float gap_max = 0, gap_min = 1e9f, aim = 0, first = 0;
    for (int i = 0; i < n_shot; i++) {
        int l = (int)lroundf((shot[i].n - 10) / GAP);
        float want = l == 1 ? -90.0f*D2R : 90.0f*D2R, d = shot[i].yaw - want;
        if (l < 0 || l > 2 || fabsf(shot[i].n - 10 - GAP*(float)l) > 0.5f) { stray++; continue; }
        aim = fmaxf(aim, fabsf(atan2f(sinf(d), cosf(d))) / D2R);
        if (per[l]) { float g1 = fabsf(shot[i].e - shot[i-1].e); gap_max = fmaxf(gap_max, g1); gap_min = fminf(gap_min, g1); }
        else first = fmaxf(first, fabsf(shot[i].e - (l == 1 ? 5 + LEN : 5)));
        per[l]++;
    }
    printf("photos    : %d+%d+%d%s, %.2f..%.2f m apart (want %.0f), first %.2f m from the line start, nose within %.0f deg of the line, pulse %.0f ms\n",
           per[0], per[1], per[2], with_pause ? " with a pause" : "", gap_min, gap_max, D, first, aim, pulse_min*1000);
    CHECK(stray == 0 && per[1] == 11 && per[2] == 11 && (with_pause ? per[0] >= 11 && per[0] <= 13 : per[0] == 11));
    CHECK(gap_max < D + 0.4f && (with_pause || gap_min > D - 0.4f));
    CHECK(first < 0.6f && aim < 12.0f && pulse_min > 0.08f && pulse_min < 0.15f);
    CHECK((int)w.v.photos == n_shot);

    uint8_t pl[8] = {1, 1, 0}; n_items = 0;
    tell(MAV_ID_MISSION_REQUEST_LIST, pl, 3);
    static mav_mission_item back[40];
    int cnt = n_items, on = 0, off = 0;
    for (int i = 0; i < cnt && i < 40; i++) {
        mav_mission_request q = {(uint16_t)i, 1, 1, 0};
        tell(MAV_ID_MISSION_REQUEST_INT, pl, mav_enc_mission_request_int(&q, pl));
        back[i] = got;
        if (got.command == 206) { if (got.p1 == D) on++; else if (got.p1 == 0) off++; }
    }
    CHECK(on == 3 && off == 2 && upload(back, cnt) == MAV_MISSION_ACCEPTED);
    m[3] = cam_item(NAN); CHECK(upload(m, k) != MAV_MISSION_ACCEPTED);
}

int main(void)
{
    photo_survey(0);
    photo_survey(1);
    orbit(10, 3, 1);
    orbit(20, 5, 2);
    orbit(5, 8, 1);
    roi_details();
    hover_end();
    fly_here();
    fly_here_refused();
    fly_here_in_mission();
    bad_values_refused();
    pause_resume();
    pause_in_climb();
    pause_refused_in_failsafe();
    land_end();
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
