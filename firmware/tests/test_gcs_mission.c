/* Mission upload through the real ground-station link: which altitude frames are taken.
 * MAVLink has two numbers for each (3 and 6 relative, 10 and 11 terrain); they mean the same in
 * MISSION_ITEM_INT and ground stations send either. */
#include "harness.h"
#include "../link/fc_gcs.h"
#include <string.h>

static int ack_type;                                      /* last MISSION_ACK, -1 none */
static void on_send(void *ctx, const uint8_t *b, int n)
{
    (void)ctx;
    fc_mav_rx r; fc_mav_rx_init(&r);
    for (int i = 0; i < n; i++)
        if (fc_mav_parse(&r, b[i]) && r.msgid == MAV_ID_MISSION_ACK) ack_type = r.payload[2];
}

static world w;
static fc_gcs g;
static fc_mav_tx gcs = {255, 190, 0};

static void tell(uint32_t id, const uint8_t *pl, int len)
{
    uint8_t f[FC_MAV_FRAME_MAX];
    int n = fc_mav_pack(&gcs, id, pl, len, f);
    fc_gcs_receive(&g, &w.v, &w.in, f, n);
}

/* takeoff + speed + two waypoints in the given frames + RTL, as our ground station sends a route */
static int upload(int frame1, int frame2)
{
    uint8_t pl[255];
    world_init(&w, 2.5f);
    fc_gcs_init(&g, &w.v, 1, on_send, 0);
    fc_gcs_set_origin(&g, 23.8580, 90.2667, 12.0);
    ack_type = -1;
    mav_mission_count c = {5, 1, 1, MAV_MISSION_TYPE_MISSION};
    tell(MAV_ID_MISSION_COUNT, pl, mav_enc_mission_count(&c, pl));
    mav_mission_item it[5]; memset(it, 0, sizeof it);
    it[0].command = MAV_CMD_NAV_TAKEOFF;    it[0].frame = 3; it[0].z = 10;
    it[1].command = MAV_CMD_DO_CHANGE_SPEED; it[1].frame = 2; it[1].p1 = 1; it[1].p2 = 4;
    it[2].command = MAV_CMD_NAV_WAYPOINT;   it[2].frame = (uint8_t)frame1;
    it[3].command = MAV_CMD_NAV_WAYPOINT;   it[3].frame = (uint8_t)frame2;
    it[4].command = MAV_CMD_NAV_RETURN_TO_LAUNCH; it[4].frame = 2;
    for (int i = 2; i < 4; i++) { it[i].x = 238580000 + 2000 * (i - 1); it[i].y = 902667000; it[i].z = 10; }
    for (int i = 0; i < 5; i++) {
        it[i].seq = (uint16_t)i; it[i].tsys = 1; it[i].tcomp = 1; it[i].autocontinue = 1;
        tell(MAV_ID_MISSION_ITEM_INT, pl, mav_enc_mission_item(&it[i], pl));
    }
    return ack_type;
}

int main(void)
{
    CHECK(upload(6, 6) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2 && !w.v.terrain_follow);
    CHECK(upload(3, 3) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2 && !w.v.terrain_follow);
    CHECK(fabsf(w.v.mission.wp[0].alt - 10.0f) < 1e-4f && fabsf(w.v.mission.wp[0].speed - 4.0f) < 1e-4f);
    CHECK(upload(11, 11) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2 && w.v.terrain_follow);
    CHECK(upload(10, 10) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2 && w.v.terrain_follow);
    CHECK(upload(3, 6) == MAV_MISSION_ACCEPTED && w.v.mission.count == 2);      /* same meaning */
    CHECK(upload(3, 10) == MAV_MISSION_UNSUPPORTED_FRAME);                       /* mixed: refused */
    CHECK(upload(0, 0) == MAV_MISSION_UNSUPPORTED_FRAME);                        /* above sea level: refused */
    CHECK(upload(5, 5) == MAV_MISSION_UNSUPPORTED_FRAME);
    printf("frames    : relative 3/6 and terrain 10/11 taken alike; mixed and above-sea-level refused\n");
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
