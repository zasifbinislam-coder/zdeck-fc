#ifndef FC_VEHICLE_H
#define FC_VEHICLE_H

#include "fc_alt.h"
#include "fc_pos.h"
#include "fc_mission.h"
#include "fc_spray.h"
#include "fc_terrain.h"
#include "fc_fence.h"

/* Top level: arming, flight modes and failsafes. Takes pilot input + state estimate,
 * produces motor commands. This is the only place that decides what the aircraft does. */

typedef enum {
    FC_MODE_STABILIZE,   /* sticks = angle, throttle = thrust */
    FC_MODE_ALTHOLD,     /* sticks = angle, throttle = climb rate */
    FC_MODE_LOITER,      /* sticks = ground velocity, throttle = climb rate */
    FC_MODE_RTL,         /* climb, fly home, land */
    FC_MODE_LAND,        /* descend and disarm */
    FC_MODE_AUTO         /* fly the mission; when it is done RTL, Land or Loiter, as it says */
} fc_mode;

/* failsafe flags */
#define FC_FS_RC        1u
#define FC_FS_GNSS      2u
#define FC_FS_BATT_LOW  4u
#define FC_FS_BATT_CRIT 8u
#define FC_FS_TANK      16u   /* spray tank ran dry during a mission */
#define FC_FS_VIBE      32u   /* accelerometer clipping most of the time: attitude untrustworthy */
#define FC_FS_RADAR     64u   /* terrain-following mission lost its radar */
#define FC_CAM_PULSE    0.1f  /* s: shutter line high for one picture, and at least as long low after it */
#define FC_FS_FENCE     128u  /* outside the geofence */

/* reasons arming is refused */
#define FC_PA_RC        1u
#define FC_PA_THROTTLE  2u
#define FC_PA_SENSORS   4u
#define FC_PA_GNSS      8u
#define FC_PA_BATT      16u
#define FC_PA_TILT      32u
#define FC_PA_MODE      64u
#define FC_PA_FENCE     128u  /* fence on, and outside it or no position */

typedef struct {
    /* pilot. roll: + = right, pitch: + = nose up (fly backward), yaw: + = clockwise. -1..1 */
    float roll, pitch, yaw;
    float throttle;      /* 0..1 */
    int   arm;           /* arm switch */
    int   kill;          /* emergency motor stop */
    fc_mode mode;        /* mode switch */
    /* health */
    int   rc_ok;         /* a valid RC frame is present right now */
    int   gnss_ok;       /* position estimate is trustworthy */
    int   sensors_ok;    /* IMU/baro healthy and gyro calibrated */
    float batt_v;
    float flow_lpm;      /* spray flow meter */
    float clip_ratio;    /* fraction of accelerometer samples clipped in the last loop */
    float range_m;       /* downward radar distance along body z, m ... */
    int   range_new;     /* ... and 1 on the loop a new reading arrived */
    /* state estimate (from the EKF) */
    fc_quat q;
    fc_vec3 gyro;        /* bias-corrected body rate */
    fc_vec3 vel, pos;    /* NED */
} fc_inputs;

typedef struct {
    /* configuration */
    float max_angle, max_yaw_rate;       /* rad, rad/s */
    float stick_climb, stick_descend;    /* m/s at full stick */
    float loiter_speed;                  /* m/s at full stick */
    float rtl_alt;                       /* m above home */
    float land_speed, land_speed_final, land_slow_alt;
    float batt_low_v, batt_crit_v;
    float idle;                          /* motor command when armed on the ground */
    int   terrain_follow;                /* mission altitudes are heights above the crop (radar) */
    float terrain_min_agl;               /* RTL stays at least this high above the crop */
    float terrain_kp;                    /* height P gain while following terrain, (m/s)/m */

    fc_mixer    mixer;
    fc_att_ctrl att;
    fc_pid      pr, pp, py;
    fc_alt_ctrl alt;
    fc_pos_ctrl pos;
    fc_mission  mission;
    fc_spray    spray;
    fc_terrain  terrain;
    fc_fence    fence;

    /* requests from the ground station (fc_gcs), consumed by the next update */
    int      gcs_arm;                    /* 1 arm, -1 disarm (landed only), -2 force disarm */
    int      gcs_mode;                   /* -1 none, else an fc_mode */
    int      gcs_hold;                   /* 1: stop and hold here, if (now) in Loiter */
    int      gcs_goto;                   /* 1: fly to gcs_goto_* in Loiter (the link has checked it) */
    float    gcs_goto_n, gcs_goto_e, gcs_goto_alt;   /* local NED north/east, altitude up */
    float    gcs_takeoff;                /* > 0: take off to this height (Loiter/AltHold, on the ground) */

    /* outputs besides the motors */
    float    pump;                       /* spray pump command 0..1 */
    int      spray_on;
    int      cam;                        /* camera shutter line: 1 for FC_CAM_PULSE at each photo */
    unsigned photos;                     /* taken since the mission was started from its beginning */

    /* state */
    int      armed, landed, home_valid;
    int      gcs_armed;                  /* armed by the ground station, not the switch */
    int      takeoff_active;
    float    takeoff_alt;
    int      cam_on;                     /* taking pictures by distance */
    float    cam_t, cam_n, cam_e;        /* s since the last picture, and where it was */
    int      goto_active;                /* Loiter is flying to goto_*; a stick movement ends it */
    float    goto_n, goto_e, goto_alt;
    fc_mode  mode;
    unsigned failsafe, prearm_fail, mode_refused;
    fc_vec3  home;
    int      rtl_phase;                  /* 0 climb, 1 return, 2 land */
#define FC_RTL_ROUTE 12
    fc_pt    rtl_route[FC_RTL_ROUTE];    /* way home inside the fence (empty: straight) */
    int      rtl_route_n, rtl_route_i;

    /* internal */
    fc_mode  mode_prev, mode_req_prev;
    int      arm_prev, sat, pos_active;
    fc_vec3  pos_sp;
    float    alt_sp, yaw_sp, rtl_target_alt, thrust, last_throttle, climb_ff;
    float    rc_lost_t, batt_low_t, batt_crit_t, land_t;
    float    flow_ok_n, flow_ok_e;       /* last place the spray was really flowing */
    float    last_n, last_e;             /* position of the latest update */
    int      auto_flew;                  /* this mission segment has been airborne */
    float    clip_lp;                    /* clip ratio, 2 s low-pass */
    float    fence_room_trig;            /* room when the fence failsafe last acted */
    float    vibe_limit;                 /* clip_lp above this -> Land */
} fc_vehicle;

void fc_vehicle_init(fc_vehicle *v);     /* quad X, gains for the 1.5 kg simulated airframe */
void fc_vehicle_update(fc_vehicle *v, const fc_inputs *in, float dt, float out[FC_MAX_MOTORS]);
const char *fc_mode_name(fc_mode m);

#endif
