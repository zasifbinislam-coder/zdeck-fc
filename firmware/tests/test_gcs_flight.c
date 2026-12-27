/* Missions flown from the ground station, every order sent as a MAVLink message:
 * pause and resume, and where a mission ends (home, or a Land item). */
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

static void fly(float secs)
{
    static fc_gcs_sensors sn;
    for (int n = (int)(secs / DT); n > 0; n--) {
        w.in.throttle = w.v.armed ? 0.5f : 0.0f;
        tick(&w);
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
    if (cmd == MAV_CMD_NAV_WAYPOINT || cmd == MAV_CMD_NAV_LAND) {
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

int main(void)
{
    pause_resume();
    pause_in_climb();
    pause_refused_in_failsafe();
    land_end();
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
