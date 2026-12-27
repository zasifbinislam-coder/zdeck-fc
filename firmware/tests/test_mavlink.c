/* MAVLink framing and messages, byte-for-byte against frames packed by pymavlink
 * (tests/data/mavlink_golden.h). */
#include "../link/fc_mavlink.h"
#include "data/mavlink_golden.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int same(const char *name, const uint8_t *a, int na, const uint8_t *b, int nb)
{
    if (na == nb && !memcmp(a, b, (size_t)na)) return 1;
    printf("  %s differs (ours %d bytes, pymavlink %d):\n   ours:", name, na, nb);
    for (int i = 0; i < na; i++) printf(" %02x", a[i]);
    printf("\n   ref: ");
    for (int i = 0; i < nb; i++) printf(" %02x", b[i]);
    printf("\n");
    return 0;
}
#define SAME(name, frame, len) CHECK(same(#name, frame, len, g_##name, (int)sizeof g_##name))

static int parse_all(fc_mav_rx *r, const uint8_t *b, int n)
{
    int got = 0;
    for (int i = 0; i < n; i++) got += fc_mav_parse(r, b[i]);
    return got;
}

int main(void)
{
    fc_mav_tx tx = {1, 1, 0};
    uint8_t pl[255], f[FC_MAV_FRAME_MAX];
    int n = 0;

    /* ---- out: identical bytes (pymavlink pack() leaves seq at 0) ---- */
    mav_heartbeat hb = {5, 2, 0, 0x91, 4};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_HEARTBEAT, pl, mav_enc_heartbeat(&hb, pl), f); SAME(heartbeat, f, n);
    mav_sys_status ss = {0x21, 0x21, 0x21, 250, 15800, -1, 87, 0, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_SYS_STATUS, pl, mav_enc_sys_status(&ss, pl), f); SAME(sys_status, f, n);
    mav_attitude at = {123456, 0.1f, -0.2f, 1.5f, 0.01f, -0.02f, 0.03f};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_ATTITUDE, pl, mav_enc_attitude(&at, pl), f); SAME(attitude, f, n);
    mav_global_pos gp = {5000, 237000000, 904000000, 12345, 3000, 120, -340, 5, 9000};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_GLOBAL_POSITION_INT, pl, mav_enc_global_pos(&gp, pl), f); SAME(global_pos, f, n);
    mav_gps_raw gr = {9876543210ull, 237000123, 904000456, 15000, 80, 120, 450, 18000, 6, 28, 15100, 14, 20, 30, 0, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_GPS_RAW_INT, pl, mav_enc_gps_raw(&gr, pl), f); SAME(gps_raw, f, n);
    mav_statustext st = {4, "Fence breach: RTL"};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_STATUSTEXT, pl, mav_enc_statustext(&st, pl), f); SAME(statustext, f, n);
    mav_param_value pv = {15.0f, 42, 7, "RTL_ALT", 9};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_PARAM_VALUE, pl, mav_enc_param_value(&pv, pl), f); SAME(param_value, f, n);
    mav_mission_item mi = {0, 0, 0, NAN, 237001000, 904002000, 2.5f, 3, 16, 1, 1, 11, 0, 1, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_MISSION_ITEM_INT, pl, mav_enc_mission_item(&mi, pl), f); SAME(mission_item, f, n);
    mav_mission_ack ma = {255, 190, 0, 1};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_MISSION_ACK, pl, mav_enc_mission_ack(&ma, pl), f); SAME(mission_ack, f, n);
    mav_distance ds = {777, 30, 3000, 250, 3, 0, 25, 0, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_DISTANCE_SENSOR, pl, mav_enc_distance(&ds, pl), f); SAME(distance, f, n);
    mav_command_ack ca = {400, 0, 0, 0, 0, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_COMMAND_ACK, pl, mav_enc_command_ack(&ca, pl), f); SAME(command_ack, f, n);
    mav_home hm = {237000000, 904000000, 10000, 0, 0, 0};
    tx.seq = 0; n = fc_mav_pack(&tx, MAV_ID_HOME_POSITION, pl, mav_enc_home(&hm, pl), f); SAME(home, f, n);

    /* ---- in: frames a GCS sends ---- */
    fc_mav_rx r; fc_mav_rx_init(&r);
    CHECK(parse_all(&r, g_in_cmd_arm, sizeof g_in_cmd_arm) == 1 && r.msgid == MAV_ID_COMMAND_LONG);
    mav_command_long cl; mav_dec_command_long(r.payload, &cl);
    CHECK(r.sysid == 255 && r.compid == 190 && cl.command == 400 && cl.p[0] == 1.0f && cl.tsys == 1);
    CHECK(parse_all(&r, g_in_cmd_int, sizeof g_in_cmd_int) == 1 && r.msgid == MAV_ID_COMMAND_INT);
    mav_command_int ci; mav_dec_command_int(r.payload, &ci);
    CHECK(ci.command == 192 && ci.tsys == 1 && ci.tcomp == 1 && ci.frame == 6 && ci.p[1] == 1.0f && isnan(ci.p[3]));
    CHECK(ci.x == 237001000 && ci.y == 904002000 && ci.z == 12.5f);
    CHECK(parse_all(&r, g_in_param_set, sizeof g_in_param_set) == 1 && r.msgid == MAV_ID_PARAM_SET);
    mav_param_set ps; mav_dec_param_set(r.payload, &ps);
    CHECK(!strcmp(ps.id, "FENCE_ALT_MAX") && ps.value == 25.0f && ps.type == 9);
    CHECK(parse_all(&r, g_in_count_fence, sizeof g_in_count_fence) == 1);
    mav_mission_count mc; mav_dec_mission_count(r.payload, &mc);
    CHECK(mc.count == 5 && mc.mission_type == MAV_MISSION_TYPE_FENCE);
    CHECK(parse_all(&r, g_in_item, sizeof g_in_item) == 1);
    mav_mission_item it; mav_dec_mission_item(r.payload, &it);
    CHECK(it.seq == 2 && it.frame == 6 && it.command == 16 && it.x == 237001000 && it.y == 904002000 && it.z == 3.0f);
    CHECK(parse_all(&r, g_in_hb, sizeof g_in_hb) == 1 && r.msgid == MAV_ID_HEARTBEAT);
    CHECK(parse_all(&r, g_in_v1_req_list, sizeof g_in_v1_req_list) == 1 && r.msgid == MAV_ID_PARAM_REQUEST_LIST);

    /* our own frames parse back, garbage in between, a corrupted byte is caught */
    uint8_t stream[600]; int sn = 0;
    stream[sn++] = 0x55; stream[sn++] = 0xFD; stream[sn++] = 0x03;          /* junk + a false start */
    memcpy(stream + sn, g_attitude, sizeof g_attitude); sn += (int)sizeof g_attitude;
    memcpy(stream + sn, g_mission_item, sizeof g_mission_item); sn += (int)sizeof g_mission_item;
    fc_mav_rx_init(&r);
    int got = parse_all(&r, stream, sn);
    unsigned good = r.good;
    uint8_t bad[sizeof g_statustext]; memcpy(bad, g_statustext, sizeof bad); bad[15] ^= 0x10;
    int got_bad = parse_all(&r, bad, (int)sizeof bad);
    int got_after = parse_all(&r, g_heartbeat, (int)sizeof g_heartbeat);
    printf("parser    : junk + false start skipped (%d of 2 frames recovered, %u good), bit error rejected (%u), next frame fine\n",
           got, good, r.bad_crc);
    CHECK(got >= 1 && got_bad == 0 && r.bad_crc >= 1 && got_after == 1);
    /* (the false start may swallow the first frame: MAVLink has no resync inside a frame; the
     *  bad CRC drops it and the parser is back in sync at the next frame) */

    /* zero-truncated payload is zero-extended on receive */
    fc_mav_rx_init(&r);
    CHECK(parse_all(&r, g_command_ack, sizeof g_command_ack) == 1);
    CHECK(r.payload[0] == 0x90 && r.payload[1] == 0x01 && r.payload[2] == 0 && r.payload[9] == 0);

    printf("frames    : 12 message types byte-identical to pymavlink; v1 and v2 frames from a GCS decoded\n");
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
