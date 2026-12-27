#ifndef FC_GCS_H
#define FC_GCS_H

#include "fc_mavlink.h"
#include "fc_param.h"
#include "../drivers/fc_geo.h"

/* Ground-station link over MAVLink 2 (QGroundControl, Mission Planner, MAVProxy, our own app).
 *
 *  out: HEARTBEAT, SYS_STATUS, EXTENDED_SYS_STATE, ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT,
 *       VFR_HUD, DISTANCE_SENSOR (radar), MISSION_CURRENT, HOME_POSITION, STATUSTEXT on events
 *  in:  COMMAND_LONG  arm/disarm (400, 21196 = force), DO_SET_MODE (custom mode = fc_mode),
 *                     RTL (20), LAND (21), TAKEOFF (22, p7 = m), MISSION_START (300),
 *                     DO_PAUSE_CONTINUE (193: p1 0 = hold in Loiter, 1 = go on from the break point),
 *                     DO_FENCE_ENABLE (207), USER_1 (31010) = plan spray lanes over the fence
 *                     polygon: p1 swath m, p2 lane heading deg (-1 auto), p3 height m, p4 speed m/s
 *       SET_MODE, PARAM_REQUEST_LIST/READ, PARAM_SET
 *       COMMAND_INT   DO_REPOSITION (192) = fly here in Loiter: frame 3/6, height above home; speed
 *                     and yaw parameters are not used
 *       mission protocol (upload + download, MISSION_CLEAR_ALL) for
 *         missions: NAV_WAYPOINT in frame 3/6 (relative alt) or 10/11 (terrain alt = terrain following),
 *                   DO_CHANGE_SPEED, DO_SPRAYER (ardupilotmega 216: spray on the following legs);
 *                   LAND as the last item: land there (no position: at the last waypoint),
 *                   LOITER_UNLIM as the last item: hover there, else RTL;
 *                   DO_SET_ROI (201, 195; 197 or no position = off): nose on that point, and no
 *                   stops between the waypoints (orbits); its height is not used;
 *                   DO_SET_CAM_TRIGG_DIST (206: p1 m between pictures, 0 = off);
 *                   TAKEOFF/RTL items are accepted and ignored (the vehicle does those itself)
 *         fences:   polygon vertices, inclusion (5001, one) and exclusion (5002, up to 4)
 * Positions in lat/lon need the local origin (home / EKF origin) set first. */

#define FC_GCS_GOTO_MAX 1000.0f   /* m: a "fly here" further away than this is taken for a mistake */

typedef void (*fc_gcs_send_fn)(void *ctx, const uint8_t *buf, int len);

typedef struct {
    uint64_t time_us;
    uint8_t  fix_type, sats;     /* GNSS receiver, for GPS_RAW_INT */
    double   lat, lon;           /* receiver fix */
    float    h_msl, h_acc, v_acc, vel_acc;
    float    batt_a;             /* A, < 0 unknown */
} fc_gcs_sensors;

typedef struct {
    fc_mav_tx       tx;
    fc_mav_rx       rx;
    fc_gcs_send_fn  send;
    void           *ctx;
    fc_params       params;
    fc_geo_origin   origin;
    int             origin_ok;

    uint8_t  gcs_sys, gcs_comp;
    float    t, t_gcs;                         /* s since start, s since a GCS heartbeat */
    float    next_1hz, next_att, next_pos, next_gps, next_hud, next_rng, next_home;
    int      param_next;                       /* streaming the parameter list; -1 = idle */

    /* upload in progress */
    int      up_active, up_type, up_count, up_next, up_tries;
    float    up_t;
    float    up_speed; int up_spray, up_roi, up_terrain, up_poly_left, up_poly_kind; float up_photo;
    fc_mission up_mission;
    fc_fence   up_fence;

    /* a command whose result is known only after the vehicle's next update */
    int      pend_cmd, pend_mode;
    int      pend_wait, pend_age;

    /* to report changes */
    int      last_mode, last_armed, last_done;
    unsigned last_fs, last_refused;
    unsigned tx_bytes, rx_msgs;
    unsigned param_changes;                    /* successful PARAM_SETs: the board saves after these */
} fc_gcs;

void fc_gcs_init(fc_gcs *g, fc_vehicle *v, uint8_t sysid, fc_gcs_send_fn send, void *ctx);
void fc_gcs_set_origin(fc_gcs *g, double lat, double lon, double h);
/* Bytes from the radio / USB / UDP. */
void fc_gcs_receive(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const uint8_t *buf, int n);
/* After every fc_vehicle_update (or at >= 50 Hz): replies, telemetry, retries, event messages. */
void fc_gcs_update(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const fc_gcs_sensors *s, float dt);
void fc_gcs_text(fc_gcs *g, int severity, const char *fmt, ...);

#endif
