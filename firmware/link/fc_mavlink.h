#ifndef FC_MAVLINK_H
#define FC_MAVLINK_H

#include <stdint.h>

/* MAVLink v2 framing and the messages this autopilot uses, written by hand (no generator).
 * Wire layouts, ids and CRC extras were checked against pymavlink's common dialect
 * (tests/test_mavlink.c holds frames produced by pymavlink). Sends v2 with trailing zero bytes
 * cut; receives v1 and v2. Signed frames are not accepted (no signing support yet). */

#define FC_MAV_STX_V1    0xFE
#define FC_MAV_STX_V2    0xFD
#define FC_MAV_MAX_LEN   255
#define FC_MAV_FRAME_MAX (10 + FC_MAV_MAX_LEN + 2)

/* message ids */
#define MAV_ID_HEARTBEAT            0
#define MAV_ID_SYS_STATUS           1
#define MAV_ID_SET_MODE             11
#define MAV_ID_PARAM_REQUEST_READ   20
#define MAV_ID_PARAM_REQUEST_LIST   21
#define MAV_ID_PARAM_VALUE          22
#define MAV_ID_PARAM_SET            23
#define MAV_ID_GPS_RAW_INT          24
#define MAV_ID_ATTITUDE             30
#define MAV_ID_GLOBAL_POSITION_INT  33
#define MAV_ID_MISSION_REQUEST      40
#define MAV_ID_MISSION_SET_CURRENT  41
#define MAV_ID_MISSION_CURRENT      42
#define MAV_ID_MISSION_REQUEST_LIST 43
#define MAV_ID_MISSION_COUNT        44
#define MAV_ID_MISSION_CLEAR_ALL    45
#define MAV_ID_MISSION_ACK          47
#define MAV_ID_MISSION_REQUEST_INT  51
#define MAV_ID_MISSION_ITEM_INT     73
#define MAV_ID_VFR_HUD              74
#define MAV_ID_COMMAND_INT          75
#define MAV_ID_COMMAND_LONG         76
#define MAV_ID_COMMAND_ACK          77
#define MAV_ID_DISTANCE_SENSOR      132
#define MAV_ID_HOME_POSITION        242
#define MAV_ID_EXTENDED_SYS_STATE   245
#define MAV_ID_STATUSTEXT           253

/* enums used (values from the common / ardupilotmega dialects) */
#define MAV_CMD_NAV_WAYPOINT          16
#define MAV_CMD_NAV_LOITER_UNLIM      17
#define MAV_CMD_NAV_RETURN_TO_LAUNCH  20
#define MAV_CMD_NAV_LAND              21
#define MAV_CMD_NAV_TAKEOFF           22
#define MAV_CMD_DO_SET_MODE           176
#define MAV_CMD_DO_CHANGE_SPEED       178
#define MAV_CMD_DO_REPOSITION         192
#define MAV_CMD_DO_PAUSE_CONTINUE     193
#define MAV_CMD_DO_SET_ROI_LOCATION   195
#define MAV_CMD_DO_SET_ROI_NONE       197
#define MAV_CMD_DO_SET_ROI            201
#define MAV_CMD_DO_SET_CAM_TRIGG_DIST 206
#define MAV_CMD_DO_FENCE_ENABLE       207
#define MAV_CMD_DO_SPRAYER            216    /* ardupilotmega dialect */
#define MAV_CMD_MISSION_START         300
#define MAV_CMD_COMPONENT_ARM_DISARM  400
#define MAV_CMD_REQUEST_MESSAGE       512
#define MAV_CMD_FENCE_VERTEX_INCL     5001
#define MAV_CMD_FENCE_VERTEX_EXCL     5002
#define MAV_CMD_USER_1                31010  /* here: plan spray lanes over the fence polygon */

/* the plain and the _INT number of a frame mean the same in MISSION_ITEM_INT; senders use either */
#define MAV_FRAME_GLOBAL_RELATIVE_ALT     3
#define MAV_FRAME_GLOBAL_TERRAIN_ALT      10
#define MAV_FRAME_GLOBAL_INT              5
#define MAV_FRAME_GLOBAL_RELATIVE_ALT_INT 6
#define MAV_FRAME_GLOBAL_TERRAIN_ALT_INT  11

#define MAV_RESULT_ACCEPTED     0
#define MAV_RESULT_TEMP_REJECT  1
#define MAV_RESULT_DENIED       2
#define MAV_RESULT_UNSUPPORTED  3
#define MAV_RESULT_FAILED       4

#define MAV_MISSION_ACCEPTED          0
#define MAV_MISSION_ERROR             1
#define MAV_MISSION_UNSUPPORTED_FRAME 2
#define MAV_MISSION_UNSUPPORTED       3
#define MAV_MISSION_NO_SPACE          4
#define MAV_MISSION_INVALID_SEQUENCE  13
#define MAV_MISSION_DENIED            14
#define MAV_MISSION_TYPE_MISSION      0
#define MAV_MISSION_TYPE_FENCE        1

#define MAV_SEVERITY_CRITICAL 2
#define MAV_SEVERITY_WARNING  4
#define MAV_SEVERITY_NOTICE   5
#define MAV_SEVERITY_INFO     6

/* ---- framing ---- */
uint16_t fc_mav_crc(const uint8_t *buf, int len, uint16_t crc);      /* CRC-16/MCRF4XX, start 0xFFFF */
/* CRC extra and full payload length of a known message; 0 if unknown. */
int      fc_mav_msg_info(uint32_t msgid, uint8_t *crc_extra, uint8_t *len);

typedef struct { uint8_t sysid, compid, seq; } fc_mav_tx;
/* Frame a payload (full length; trailing zeros are cut). Returns the frame length. */
int fc_mav_pack(fc_mav_tx *t, uint32_t msgid, const uint8_t *payload, int len, uint8_t *out);

typedef struct {
    int      state, idx, v2;
    uint8_t  hdr[10], len, crc_lo;
    uint16_t crc;
    /* the last complete message: payload zero-extended to its full length */
    uint32_t msgid;
    uint8_t  sysid, compid, seq;
    uint8_t  payload[FC_MAV_MAX_LEN];
    unsigned good, bad_crc, unknown, signed_dropped;
} fc_mav_rx;
void fc_mav_rx_init(fc_mav_rx *r);
/* Returns 1 when a complete, CRC-valid, known message is ready in r. */
int  fc_mav_parse(fc_mav_rx *r, uint8_t b);

/* ---- messages: out ---- */
typedef struct { uint32_t custom_mode; uint8_t type, autopilot, base_mode, system_status; } mav_heartbeat;
typedef struct {
    uint32_t present, enabled, health; uint16_t load, voltage_mv; int16_t current_ca; int8_t remaining;
    uint16_t drop_rate, errors_comm;
} mav_sys_status;
typedef struct {
    uint64_t time_us; int32_t lat, lon, alt_mm; uint16_t eph, epv, vel_cms, cog_cdeg;
    uint8_t fix_type, sats; int32_t alt_ell_mm; uint32_t h_acc_mm, v_acc_mm, vel_acc_mms, hdg_acc; uint16_t yaw_cdeg;
} mav_gps_raw;
typedef struct { uint32_t time_ms; float roll, pitch, yaw, p, q, r; } mav_attitude;
typedef struct { uint32_t time_ms; int32_t lat, lon, alt_mm, rel_alt_mm; int16_t vx, vy, vz; uint16_t hdg_cdeg; } mav_global_pos;
typedef struct { float airspeed, groundspeed, alt, climb; int16_t heading; uint16_t throttle; } mav_vfr_hud;
typedef struct { uint16_t command; uint8_t result, progress; int32_t param2; uint8_t tsys, tcomp; } mav_command_ack;
typedef struct { uint8_t severity; char text[51]; } mav_statustext;
typedef struct { float value; uint16_t count, index; char id[17]; uint8_t type; } mav_param_value;
typedef struct { uint16_t count; uint8_t tsys, tcomp, mission_type; } mav_mission_count;
typedef struct { uint16_t seq; uint8_t tsys, tcomp, mission_type; } mav_mission_request;
typedef struct {
    float p1, p2, p3, p4; int32_t x, y; float z; uint16_t seq, command;
    uint8_t tsys, tcomp, frame, current, autocontinue, mission_type;
} mav_mission_item;
typedef struct { uint8_t tsys, tcomp, type, mission_type; } mav_mission_ack;
typedef struct { uint16_t seq, total; uint8_t state, mode; } mav_mission_current;
typedef struct {
    uint32_t time_ms; uint16_t min_cm, max_cm, cur_cm; uint8_t type, id, orientation, covariance; uint8_t quality;
} mav_distance;
typedef struct { int32_t lat, lon, alt_mm; float x, y, z; } mav_home;
typedef struct { uint8_t vtol_state, landed_state; } mav_ext_state;

int mav_enc_heartbeat(const mav_heartbeat *m, uint8_t *p);
int mav_enc_sys_status(const mav_sys_status *m, uint8_t *p);
int mav_enc_gps_raw(const mav_gps_raw *m, uint8_t *p);
int mav_enc_attitude(const mav_attitude *m, uint8_t *p);
int mav_enc_global_pos(const mav_global_pos *m, uint8_t *p);
int mav_enc_vfr_hud(const mav_vfr_hud *m, uint8_t *p);
int mav_enc_command_ack(const mav_command_ack *m, uint8_t *p);
int mav_enc_statustext(const mav_statustext *m, uint8_t *p);
int mav_enc_param_value(const mav_param_value *m, uint8_t *p);
int mav_enc_mission_count(const mav_mission_count *m, uint8_t *p);
int mav_enc_mission_request_int(const mav_mission_request *m, uint8_t *p);
int mav_enc_mission_item(const mav_mission_item *m, uint8_t *p);
int mav_enc_mission_ack(const mav_mission_ack *m, uint8_t *p);
int mav_enc_mission_current(const mav_mission_current *m, uint8_t *p);
int mav_enc_distance(const mav_distance *m, uint8_t *p);
int mav_enc_home(const mav_home *m, uint8_t *p);
int mav_enc_ext_state(const mav_ext_state *m, uint8_t *p);

/* ---- messages: in (decode from a zero-extended payload) ---- */
typedef struct { float p[7]; uint16_t command; uint8_t tsys, tcomp, confirmation; } mav_command_long;
typedef struct { float p[4]; int32_t x, y; float z; uint16_t command; uint8_t tsys, tcomp, frame; } mav_command_int;
typedef struct { uint32_t custom_mode; uint8_t tsys, base_mode; } mav_set_mode;
typedef struct { int16_t index; uint8_t tsys, tcomp; char id[17]; } mav_param_request_read;
typedef struct { float value; uint8_t tsys, tcomp; char id[17]; uint8_t type; } mav_param_set;

void mav_dec_heartbeat(const uint8_t *p, mav_heartbeat *m);
void mav_dec_command_long(const uint8_t *p, mav_command_long *m);
void mav_dec_command_int(const uint8_t *p, mav_command_int *m);
void mav_dec_set_mode(const uint8_t *p, mav_set_mode *m);
void mav_dec_param_request_read(const uint8_t *p, mav_param_request_read *m);
void mav_dec_param_set(const uint8_t *p, mav_param_set *m);
void mav_dec_mission_count(const uint8_t *p, mav_mission_count *m);
void mav_dec_mission_request(const uint8_t *p, mav_mission_request *m);   /* REQUEST and REQUEST_INT */
void mav_dec_mission_item(const uint8_t *p, mav_mission_item *m);
void mav_dec_mission_ack(const uint8_t *p, mav_mission_ack *m);
void mav_dec_mission_list(const uint8_t *p, uint8_t *tsys, uint8_t *tcomp, uint8_t *mission_type); /* REQUEST_LIST, CLEAR_ALL */

#endif
