#include "fc_vehicle.h"
#include <math.h>
#include <string.h>

#define D2R 0.01745329252f

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float wrap_pi(float a)
{
    while (a >  3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

const char *fc_mode_name(fc_mode m)
{
    static const char *n[] = {"STABILIZE", "ALTHOLD", "LOITER", "RTL", "LAND", "AUTO"};
    return (unsigned)m < 6 ? n[m] : "?";
}

void fc_vehicle_init(fc_vehicle *v)
{
    memset(v, 0, sizeof *v);
    v->max_angle = 30*D2R; v->max_yaw_rate = 1.5f;
    v->stick_climb = 2.5f; v->stick_descend = 1.5f;
    v->loiter_speed = 5.0f;
    v->rtl_alt = 15.0f;
    v->land_speed = 1.0f; v->land_speed_final = 0.5f; v->land_slow_alt = 3.0f;
    v->batt_low_v = 14.2f; v->batt_crit_v = 13.6f;   /* 4S */
    v->idle = 0.05f;
    v->vibe_limit = 0.8f;   /* in simulation flight was fine up to ~0.7 and failed above ~0.9 */

    fc_mixer_quad_x(&v->mixer);
    v->att.kp_rp = 6.0f; v->att.kp_y = 3.0f; v->att.max_rate_rp = 3.5f; v->att.max_rate_y = 2.0f;
    fc_pid_init(&v->pr, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&v->pp, 0.10f, 0.05f, 0.002f, 0.2f, 1.0f, 0.3f);
    fc_pid_init(&v->py, 0.60f, 0.05f, 0.0f,   0.2f, 1.0f, 0.3f);
    fc_alt_init(&v->alt, 0.40f);
    fc_pos_init(&v->pos);
    fc_mission_init(&v->mission);
    fc_spray_init(&v->spray, 20.0f, 4.0f, 3.0f);
    fc_terrain_init(&v->terrain);
    fc_fence_init(&v->fence);
    v->terrain_min_agl = 3.0f; v->terrain_kp = 1.5f;
    v->landed = 1;
    v->gcs_mode = -1;
    v->cam_t = 10.0f;                               /* no picture at power-up */
}

static void reset_controllers(fc_vehicle *v)
{
    fc_pid_reset(&v->pr); fc_pid_reset(&v->pp); fc_pid_reset(&v->py);
    fc_pid_reset(&v->alt.vel); fc_pid_reset(&v->pos.vn); fc_pid_reset(&v->pos.ve);
    v->sat = 0; v->pos_active = 0; v->land_t = 0;
}

/* Stop the mission and save where to continue. A mission that never left the ground saves
 * nothing. If the tank ran dry, continue where the liquid stopped, not where that was noticed. */
static void leave_mission(fc_vehicle *v)
{
    if (!v->auto_flew)                      v->mission.active = 0;
    else if (v->failsafe & FC_FS_TANK)      fc_mission_pause(&v->mission, v->flow_ok_n, v->flow_ok_e);
    else                                    fc_mission_pause(&v->mission, v->last_n, v->last_e);
    v->auto_flew = 0;
}

static void disarm(fc_vehicle *v)
{
    leave_mission(v);                       /* nothing of this flight runs on into the next */
    v->goto_active = 0; v->takeoff_active = 0;
    v->armed = 0; v->landed = 1; v->thrust = 0;
    reset_controllers(v);
}

static int needs_gnss(fc_mode m) { return m == FC_MODE_LOITER || m == FC_MODE_RTL || m == FC_MODE_AUTO; }

/* Loiter target may not go nearer than `margin` to the fence, except to come back in. Blocked
 * diagonally, it slides along the fence on the free axis. */
static void fence_limit(fc_vehicle *v, fc_vec3 old)
{
    const fc_fence *f = &v->fence;
    float r0 = fc_fence_room(f, v->home, old.x, old.y);
    fc_vec3 c[3] = {v->pos_sp, old, old};
    c[1].x = v->pos_sp.x; c[2].y = v->pos_sp.y;
    for (int i = 0; i < 3; i++) {
        float r = fc_fence_room(f, v->home, c[i].x, c[i].y);
        if (r >= f->margin || r > r0 + 1e-4f) { v->pos_sp = c[i]; return; }
    }
    v->pos_sp = old;
}

/* may the aircraft enter mode m now? (pilot switch or ground station) */
static int mode_ok(const fc_vehicle *v, const fc_inputs *in, fc_mode m, int terrain_ok)
{
    if (needs_gnss(m) && !in->gnss_ok) return 0;
    if ((m == FC_MODE_RTL || m == FC_MODE_AUTO) && !v->home_valid) return 0;   /* both end at home */
    if (m == FC_MODE_AUTO && (!fc_mission_can_start(&v->mission) || v->spray.empty)) return 0;
    if (m == FC_MODE_AUTO && v->terrain_follow && !terrain_ok) return 0;
    if (m == FC_MODE_AUTO && !fc_fence_mission_ok(&v->fence, v->home, &v->mission, in->pos.x, in->pos.y)) return 0;
    if ((v->failsafe & (FC_FS_BATT_CRIT | FC_FS_VIBE)) && m != FC_MODE_LAND) return 0;
    return 1;
}

/* throttle stick -> climb rate, with a dead zone around the middle */
static float stick_climb(const fc_vehicle *v, float t)
{
    if (t > 0.6f) return (t - 0.6f) / 0.4f * v->stick_climb;
    if (t < 0.4f) return (t - 0.4f) / 0.4f * v->stick_descend;
    return 0.0f;
}

void fc_vehicle_update(fc_vehicle *v, const fc_inputs *in, float dt, float out[FC_MAX_MOTORS])
{
    float roll, pitch, yaw;
    fc_quat_to_euler(in->q, &roll, &pitch, &yaw);
    const float alt = -in->pos.z, climb = -in->vel.z;
    const float ct = in->q.w*in->q.w - in->q.x*in->q.x - in->q.y*in->q.y + in->q.z*in->q.z;
    for (int k = 0; k < FC_MAX_MOTORS; k++) out[k] = 0.0f;
    v->pump = 0.0f; v->spray_on = 0;            /* only switched on at the end of a flying tick */

    const int cam_was_on = v->cam_on;               /* the shutter line ends its pulse whatever happens below */
    v->cam_on = 0;
    v->cam_t = fminf(v->cam_t + dt, 10.0f);
    v->cam = v->cam_t < FC_CAM_PULSE;
    v->last_n = in->pos.x; v->last_e = in->pos.y;

    /* ---- health timers ---- */
    v->rc_lost_t   = in->rc_ok ? 0.0f : v->rc_lost_t + dt;
    v->batt_low_t  = in->batt_v < v->batt_low_v  ? v->batt_low_t  + dt : 0.0f;
    v->batt_crit_t = in->batt_v < v->batt_crit_v ? v->batt_crit_t + dt : 0.0f;
    v->clip_lp += (in->clip_ratio - v->clip_lp) * dt / (2.0f + dt);
    const int rc_lost = v->rc_lost_t > 0.5f;
    fc_terrain_update(&v->terrain, in->range_m, in->range_new, in->q, alt, dt);
    const int terrain_ok = fc_terrain_ok(&v->terrain);

    if (in->rc_ok && in->kill) {
        disarm(v); v->arm_prev = in->arm;
        /* a request sent while killed must not act when the switch is released */
        v->gcs_arm = 0; v->gcs_mode = -1; v->gcs_hold = 0; v->gcs_goto = 0; v->gcs_takeoff = 0.0f;
        return;
    }

    /* ---- disarmed: pre-arm checks ---- */
    if (!v->armed) {
        unsigned f = 0;
        if (!in->rc_ok) f |= FC_PA_RC;
        else if (in->throttle > 0.05f) f |= FC_PA_THROTTLE;
        if (!in->sensors_ok) f |= FC_PA_SENSORS;
        if (needs_gnss(in->mode) && !in->gnss_ok) f |= FC_PA_GNSS;
        if (in->mode == FC_MODE_RTL || in->mode == FC_MODE_LAND || in->mode == FC_MODE_AUTO) f |= FC_PA_MODE;
        if (in->batt_v < v->batt_low_v) f |= FC_PA_BATT;
        if (ct < cosf(25*D2R)) f |= FC_PA_TILT;
        if (v->fence.enable && (!in->gnss_ok || fc_fence_breach(&v->fence, in->pos, in->pos.x, in->pos.y, alt)))
            f |= FC_PA_FENCE;
        v->prearm_fail = f;

        /* the ground station may arm too, but the RC link must be there (pilot can take over) */
        int gcs = v->gcs_arm == 1; v->gcs_arm = 0;
        v->gcs_mode = -1; v->gcs_hold = 0; v->gcs_goto = 0; v->gcs_takeoff = 0.0f;      /* only meaningful in the air: never kept */
        if (in->rc_ok) {
            int flick = in->arm && !v->arm_prev;      /* needs a fresh flick of the switch */
            if ((flick || gcs) && !f) {
                v->gcs_armed = !flick;
                reset_controllers(v);
                v->armed = 1; v->landed = 1;
                v->mode = v->mode_prev = v->mode_req_prev = in->mode;
                v->failsafe = 0; v->mode_refused = 0; v->rtl_phase = 0;
                v->home = in->pos; v->home_valid = in->gnss_ok;
                v->pos_sp = in->pos; v->alt_sp = alt; v->yaw_sp = yaw;
                v->last_throttle = 0;
            }
            v->arm_prev = in->arm;
        }
        return;
    }

    /* ---- armed: pilot / ground station disarm ---- */
    if (in->rc_ok) {
        /* armed by the ground station with the switch low: only a flick of the switch disarms */
        int sw_off = !in->arm && (!v->gcs_armed || v->arm_prev);
        if (sw_off && (v->landed || (v->mode == FC_MODE_STABILIZE && in->throttle < 0.05f))) {
            disarm(v); v->arm_prev = 0; return;
        }
        v->arm_prev = in->arm;
    }
    if (v->gcs_arm == -2 || (v->gcs_arm == -1 && v->landed)) { v->gcs_arm = 0; disarm(v); return; }
    v->gcs_arm = 0;

    /* ---- failsafes: each one acts once, when it first appears ---- */
    const int can_rtl = in->gnss_ok && v->home_valid;
    /* these two force a landing here and now; no later failsafe may turn it into a flight home */
    const unsigned must_land = FC_FS_VIBE | FC_FS_BATT_CRIT;
    if (rc_lost) {
        if (!(v->failsafe & FC_FS_RC)) {
            v->failsafe |= FC_FS_RC;
            if (v->landed) { disarm(v); return; }
            v->mode = can_rtl && !(v->failsafe & must_land) ? FC_MODE_RTL : FC_MODE_LAND;
        }
    } else if (in->rc_ok) {
        v->failsafe &= ~FC_FS_RC;
    }

    if (!in->gnss_ok) {
        if (!(v->failsafe & FC_FS_GNSS)) {
            v->failsafe |= FC_FS_GNSS;
            /* A pilot flying Loiter gets AltHold and keeps control. An autonomous flight
             * (RTL, Auto) lands where it is: hovering in AltHold would drift with nobody
             * necessarily watching, and could sit on the ground armed forever. */
            if (v->mode == FC_MODE_LOITER) v->mode = rc_lost ? FC_MODE_LAND : FC_MODE_ALTHOLD;
            else if (needs_gnss(v->mode))  v->mode = FC_MODE_LAND;
        }
    } else {
        v->failsafe &= ~FC_FS_GNSS;
    }

    if (v->armed && !v->landed && v->clip_lp > v->vibe_limit && !(v->failsafe & FC_FS_VIBE)) {
        /* the EKF can survive some clipping, but not this much: get down before attitude goes */
        v->failsafe |= FC_FS_VIBE;
        v->mode = FC_MODE_LAND;
    }

    /* geofence: go home. Acts again if the aircraft keeps going out 10 m beyond where it acted
     * (a pilot who took over in AltHold and flies further away). */
    if (v->fence.enable && in->gnss_ok && !v->landed) {
        unsigned b = fc_fence_breach(&v->fence, v->home, in->pos.x, in->pos.y, alt);
        float room = fc_fence_room(&v->fence, v->home, in->pos.x, in->pos.y);
        if (b) {
            if (!(v->failsafe & FC_FS_FENCE) || room < v->fence_room_trig - 10.0f) {
                v->failsafe |= FC_FS_FENCE;
                v->fence_room_trig = room;
                if (v->mode != FC_MODE_LAND) v->mode = can_rtl ? FC_MODE_RTL : FC_MODE_LAND;
            }
        } else {
            v->failsafe &= ~FC_FS_FENCE;
        }
    }

    /* a terrain-following mission cannot continue blind: return (with a break point) */
    if (v->terrain_follow && v->mode == FC_MODE_AUTO && !v->landed && !terrain_ok) {
        if (!(v->failsafe & FC_FS_RADAR)) {
            v->failsafe |= FC_FS_RADAR;
            v->mode = can_rtl ? FC_MODE_RTL : FC_MODE_LAND;
        }
    } else if (terrain_ok) {
        v->failsafe &= ~FC_FS_RADAR;
    }

    if (v->spray.empty && !(v->failsafe & FC_FS_TANK)) {
        v->failsafe |= FC_FS_TANK;
        if (v->mode == FC_MODE_AUTO) v->mode = can_rtl ? FC_MODE_RTL : FC_MODE_LAND;
    }

    if (v->batt_crit_t > 1.0f && !(v->failsafe & FC_FS_BATT_CRIT)) {
        v->failsafe |= FC_FS_BATT_CRIT | FC_FS_BATT_LOW;
        if (!v->landed) v->mode = FC_MODE_LAND;
    } else if (v->batt_low_t > 2.0f && !(v->failsafe & FC_FS_BATT_LOW)) {
        v->failsafe |= FC_FS_BATT_LOW;
        if (!v->landed) v->mode = can_rtl && !(v->failsafe & must_land) ? FC_MODE_RTL : FC_MODE_LAND;
    }

    /* ---- pilot mode change: only a real movement of the switch counts ---- */
    if (in->rc_ok && !rc_lost) {
        if (in->mode != v->mode_req_prev) {
            if (mode_ok(v, in, in->mode, terrain_ok)) v->mode = in->mode; else v->mode_refused++;
        }
        v->mode_req_prev = in->mode;
    }
    /* ground station mode request: same rules, works without RC (e.g. RTL during RC loss) */
    if (v->gcs_mode >= 0) {
        fc_mode m = (fc_mode)v->gcs_mode;
        v->gcs_mode = -1;
        if (m <= FC_MODE_AUTO && mode_ok(v, in, m, terrain_ok)) v->mode = m; else v->mode_refused++;
    }

    /* ---- mode entry ---- */
    if (v->mode != v->mode_prev) {
        v->alt_sp = alt; v->pos_sp = in->pos;
        v->rtl_phase = 0; v->land_t = 0;
        v->goto_active = 0;
        v->takeoff_active = 0;       /* or a later Loiter would go on climbing to the take-off height */
        v->rtl_target_alt = alt > -v->home.z + v->rtl_alt ? alt : -v->home.z + v->rtl_alt;
        if ((v->fence.enable & FC_FENCE_ALT) && v->rtl_target_alt > -v->home.z + v->fence.max_alt - 1.0f)
            v->rtl_target_alt = -v->home.z + v->fence.max_alt - 1.0f;
        if (v->mode == FC_MODE_RTL) {
            /* way home inside the fence. On the aircraft this search belongs in a slower task
             * (worst case ~10^5 segment tests); here it runs once, at RTL entry. */
            fc_pt a = {in->pos.x, in->pos.y}, b = {v->home.x, v->home.y};
            int k = fc_fence_route(&v->fence, a, b, v->rtl_route, FC_RTL_ROUTE);
            v->rtl_route_n = k > 0 ? k : 0; v->rtl_route_i = 0;
        }
        if (v->mode_prev == FC_MODE_STABILIZE)      /* start from the thrust we are flying at */
            v->alt.vel.integ = clampf(v->thrust * ct - v->alt.hover, -v->alt.vel.i_limit, v->alt.vel.i_limit);
        if (v->mode_prev == FC_MODE_AUTO) leave_mission(v);     /* leaving a mission early */
        if (v->mode == FC_MODE_AUTO) {
            /* with terrain following the mission works in heights above the crop */
            fc_mission_start(&v->mission, in->pos.x, in->pos.y,
                             v->terrain_follow ? alt - v->terrain.ground : alt);
            v->flow_ok_n = in->pos.x; v->flow_ok_e = in->pos.y;
            if (!v->mission.to_resume) v->photos = 0;
        }
        v->mode_prev = v->mode;
    }
    if (v->gcs_hold) {                              /* pause: also stops a take-off already in Loiter */
        v->gcs_hold = 0;
        if (v->mode == FC_MODE_LOITER) { v->takeoff_active = v->goto_active = 0; v->alt_sp = alt; v->pos_sp = in->pos; }
    }
    if (v->gcs_goto) {
        v->gcs_goto = 0;
        if (v->mode == FC_MODE_LOITER && !v->landed) {
            v->takeoff_active = 0; v->goto_active = 1;
            v->goto_n = v->gcs_goto_n; v->goto_e = v->gcs_goto_e; v->goto_alt = v->gcs_goto_alt;
        }
    }

    /* ---- sticks (ignored when RC is missing) ---- */
    float sr = 0, sp = 0, sy = 0, st = v->mode == FC_MODE_STABILIZE ? v->last_throttle : 0.5f;
    if (in->rc_ok) {
        sr = clampf(in->roll, -1, 1); sp = clampf(in->pitch, -1, 1); sy = clampf(in->yaw, -1, 1);
        st = clampf(in->throttle, 0, 1);
        v->last_throttle = st;
    }

    /* ---- on the ground ---- */
    const float takeoff_req = v->gcs_takeoff;
    v->gcs_takeoff = 0.0f;
    if (v->landed) {
        if (v->mode == FC_MODE_RTL || v->mode == FC_MODE_LAND) { disarm(v); return; }
        /* a battery failsafe that fired (or fires) here keeps it on the ground */
        const int flat = (v->failsafe & (FC_FS_BATT_LOW | FC_FS_BATT_CRIT)) != 0;
        int auto_to = !flat && takeoff_req > 0.0f && (v->mode == FC_MODE_LOITER || v->mode == FC_MODE_ALTHOLD);
        if (auto_to) {                                 /* take off to a height, sticks centred */
            v->landed = 0; v->takeoff_active = 1;
            v->takeoff_alt = alt + takeoff_req;
            v->alt_sp = alt;
        } else if (!flat && st > (v->mode == FC_MODE_STABILIZE ? 0.15f : 0.6f)) {
            v->landed = 0;                             /* take off */
        } else {
            reset_controllers(v);
            v->alt_sp = alt; v->pos_sp = in->pos; v->yaw_sp = yaw; v->thrust = 0;
            for (int k = 0; k < v->mixer.n; k++) out[k] = v->idle;
            return;
        }
    }

    if (v->mode == FC_MODE_AUTO) v->auto_flew = 1;

    /* ---- flight modes -> desired attitude + thrust ---- */
    if (v->mode != FC_MODE_RTL && v->mode != FC_MODE_AUTO)
        v->yaw_sp = wrap_pi(v->yaw_sp + sy * v->max_yaw_rate * dt);
    const fc_quat q_stick = fc_quat_from_euler(sr * v->max_angle, sp * v->max_angle, v->yaw_sp);
    fc_quat qd = q_stick;
    float thrust = 0, climb_sp = 0, vel_n = 0, vel_e = 0;
    v->climb_ff = 0.0f;
    int use_pos = 0, use_vel = 0, landing = 0, alt_carrot = 0, spray_leg = 0, following = 0;

    switch (v->mode) {
    case FC_MODE_STABILIZE:
        thrust = st;
        break;

    case FC_MODE_ALTHOLD:
        climb_sp = stick_climb(v, st); alt_carrot = 1;
        break;

    case FC_MODE_LOITER: {
        float fwd = -sp * v->loiter_speed, right = sr * v->loiter_speed;
        float cy = cosf(v->yaw_sp), sn = sinf(v->yaw_sp);
        fc_vec3 sp0 = v->pos_sp;
        v->pos_sp.x += (cy*fwd - sn*right) * dt;
        v->pos_sp.y += (sn*fwd + cy*right) * dt;
        climb_sp = stick_climb(v, st); alt_carrot = 1;
        if (v->goto_active && (fabsf(sr) > 0.1f || fabsf(sp) > 0.1f || climb_sp != 0.0f)) {
            v->goto_active = 0;                        /* the pilot takes over from here */
            v->pos_sp = sp0 = in->pos; v->alt_sp = alt;
        }
        if (v->goto_active) {                          /* the target moves there in a straight line */
            float gn = v->goto_n - sp0.x, ge = v->goto_e - sp0.y, gd = sqrtf(gn*gn + ge*ge);
            float step = v->loiter_speed * dt, k = gd > step ? step / gd : 1.0f;
            v->pos_sp.x = sp0.x + k*gn; v->pos_sp.y = sp0.y + k*ge;
            if (gd <= step && fabsf(alt - v->goto_alt) < 0.2f) { v->goto_active = 0; v->alt_sp = v->goto_alt; }
        } else if (v->fence.enable) fence_limit(v, sp0);
        /* do not let the target run away from the aircraft */
        float dx = v->pos_sp.x - in->pos.x, dy = v->pos_sp.y - in->pos.y;
        float d = sqrtf(dx*dx + dy*dy), dmax = v->pos.max_speed / v->pos.kp_pos;
        if (d > dmax) { v->pos_sp.x = in->pos.x + dx*dmax/d; v->pos_sp.y = in->pos.y + dy*dmax/d; }
        use_pos = 1;
        break;
    }

    case FC_MODE_RTL:
        use_pos = 1;
        /* never lower than terrain_min_agl above the crop the radar sees (rising ground on the
         * way home; a hill AHEAD needs a forward radar, which this does not have) */
        if (v->rtl_phase < 2 && terrain_ok && v->rtl_target_alt < v->terrain.ground + v->terrain_min_agl)
            v->rtl_target_alt = v->terrain.ground + v->terrain_min_agl;
        if (v->rtl_phase == 0) {
            v->alt_sp = v->rtl_target_alt;
            if (fabsf(alt - v->rtl_target_alt) < 0.5f) v->rtl_phase = 1;
        } else if (v->rtl_phase == 1) {
            v->alt_sp = v->rtl_target_alt;
            v->pos_sp.x = v->home.x; v->pos_sp.y = v->home.y;
            if (v->rtl_route_i < v->rtl_route_n - 1) {        /* bends of the fenced route */
                fc_pt c = v->rtl_route[v->rtl_route_i];
                v->pos_sp.x = c.n; v->pos_sp.y = c.e;
                float bn = c.n - in->pos.x, be = c.e - in->pos.y;
                if (sqrtf(bn*bn + be*be) < 1.5f) v->rtl_route_i++;
            }
            float dx = v->home.x - in->pos.x, dy = v->home.y - in->pos.y;
            float spd = sqrtf(in->vel.x*in->vel.x + in->vel.y*in->vel.y);
            if (sqrtf(dx*dx + dy*dy) < 0.5f && spd < 0.5f) v->rtl_phase = 2;
        } else {
            landing = 1;
        }
        break;

    case FC_MODE_LAND:
        landing = 1;
        use_pos = in->gnss_ok;                         /* without position: just hold level */
        break;

    case FC_MODE_AUTO: {
        fc_nav nav;
        float gs = sqrtf(in->vel.x*in->vel.x + in->vel.y*in->vel.y);
        if (fc_mission_nav(&v->mission, in->pos.x, in->pos.y, gs, &nav)) {
            use_vel = 1; vel_n = nav.vn; vel_e = nav.ve;
            if (!v->terrain_follow) {
                v->alt_sp = nav.alt;
            } else if (terrain_ok) {
                v->alt_sp = v->terrain.ground + nav.alt;
                v->climb_ff = v->terrain.rate;
                following = 1;
            }   /* else: radar gap, keep the last target until it comes back or the failsafe acts */
            spray_leg = nav.spray;
            if (nav.photo > 0.0f) {                    /* one at the start, then by distance flown */
                float cn = in->pos.x - v->cam_n, ce = in->pos.y - v->cam_e;
                int want = !cam_was_on || cn*cn + ce*ce >= nav.photo*nav.photo;
                v->cam_on = cam_was_on;
                if (want && v->cam_t >= 2.0f*FC_CAM_PULSE) {
                    v->cam = v->cam_on = 1; v->cam_t = 0.0f; v->photos++;
                    v->cam_n = in->pos.x; v->cam_e = in->pos.y;
                }
            }
            float an = nav.aim_n - in->pos.x, ae = nav.aim_e - in->pos.y;
            if (nav.aim && an*an + ae*ae > 1.0f) {     /* (right above it there is no direction) */
                float err = wrap_pi(atan2f(ae, an) - v->yaw_sp), lim = v->max_yaw_rate * dt;
                v->yaw_sp = wrap_pi(v->yaw_sp + clampf(err, -lim, lim));
            }
        } else {
            v->mode = v->mission.end == FC_END_LAND ? FC_MODE_LAND       /* finished; starts next tick */
                    : v->mission.end == FC_END_HOVER ? FC_MODE_LOITER : FC_MODE_RTL;
            use_pos = 1;
        }
        break;
    }
    }

    if (use_vel) {
        if (!v->pos_active) { fc_pid_reset(&v->pos.vn); fc_pid_reset(&v->pos.ve); }
        qd = fc_pos_update_vel(&v->pos, vel_n, vel_e, in->vel, v->yaw_sp, dt);
        v->pos_sp = in->pos;
    } else if (use_pos) {
        if (!v->pos_active) { fc_pid_reset(&v->pos.vn); fc_pid_reset(&v->pos.ve); }
        qd = fc_pos_update(&v->pos, v->pos_sp, in->pos, in->vel, v->yaw_sp, dt);
    } else {
        v->pos_sp = in->pos;
    }
    v->pos_active = use_pos || use_vel;

    if (landing) {
        /* Descend by moving an altitude target down at the landing speed, not by commanding a
         * climb rate alone: under accelerometer clipping the vertical velocity estimate can be
         * off by the whole descent rate, and a rate-only landing then hovered for 90 s.
         * Height is anchored to the barometer, so the target keeps it going down. */
        float rate = (alt + v->home.z) < v->land_slow_alt ? v->land_speed_final : v->land_speed;
        climb_sp = -rate;
        v->alt_sp = fminf(v->alt_sp, alt + 1.0f) - rate * dt;
        if (v->alt_sp < alt - 1.5f) v->alt_sp = alt - 1.5f;
        thrust = fc_alt_update(&v->alt, v->alt_sp, alt, climb, in->q, dt, 0);
    } else if (v->mode != FC_MODE_STABILIZE) {
        if (alt_carrot) {
            v->alt_sp = clampf(v->alt_sp + climb_sp * dt, alt - 2.0f, alt + 3.0f);
            if (v->takeoff_active) {                   /* until there, or the pilot moves the stick */
                if (climb_sp != 0.0f || alt > v->takeoff_alt - 0.2f || v->mode == FC_MODE_STABILIZE)
                    v->takeoff_active = 0;
                else
                    v->alt_sp = fminf(v->takeoff_alt, alt + 3.0f);
            }
            if (v->goto_active) v->alt_sp = clampf(v->goto_alt, alt - 2.0f, alt + 3.0f);
            if ((v->fence.enable & FC_FENCE_ALT) && climb_sp > 0.0f) {
                float top = -v->home.z + v->fence.max_alt - v->fence.margin;
                if (v->alt_sp > top) v->alt_sp = fmaxf(top, fminf(v->alt_sp, alt));
            }
        }
        /* following terrain the height loop is stiffer (simulation: mean error 0.13 -> 0.11 m) */
        const float kp = v->alt.kp_pos;
        if (following) v->alt.kp_pos = v->terrain_kp;
        thrust = fc_alt_update_ff(&v->alt, v->alt_sp, v->climb_ff, alt, climb, in->q, dt, 0);
        v->alt.kp_pos = kp;
    }
    /* The altitude integrator is not frozen on mixer saturation. At low thrust the mixer reports
     * saturation whenever attitude demand exceeds the thrust available, which says nothing about
     * the thrust loop, and landing needs this integrator free to wind thrust down. It is bounded
     * by its own i_limit instead. */

    /* ---- landing detector: asked to go down, thrust nearly off, not moving ---- */
    const int going_down = (climb_sp < 0.0f && thrust < 0.12f) ||
                           (v->mode == FC_MODE_STABILIZE && thrust < 0.05f);  /* throttle closed */
    if (going_down && fabsf(climb) < 0.3f) v->land_t += dt; else v->land_t = 0;
    if (v->land_t > 1.0f) {
        if (v->mode == FC_MODE_RTL || v->mode == FC_MODE_LAND) { disarm(v); return; }
        v->landed = 1; v->land_t = 0;
        for (int k = 0; k < v->mixer.n; k++) out[k] = v->idle;
        return;
    }

    /* ---- attitude -> rates -> motors ---- */
    fc_vec3 rs = fc_att_rate_setpoint(&v->att, in->q, qd);
    float cr = fc_pid_update(&v->pr, rs.x, in->gyro.x, dt, v->sat);
    float cp = fc_pid_update(&v->pp, rs.y, in->gyro.y, dt, v->sat);
    float cyw = fc_pid_update(&v->py, rs.z, in->gyro.z, dt, v->sat);
    if (v->land_t > 0.0f) {
        /* probably on the ground: attitude control may not raise thrust (that is what flips
         * an aircraft on touchdown), so shrink the attitude demand to fit the thrust we have */
        float need = fabsf(cr) + fabsf(cp) + fabsf(cyw);
        if (need > thrust) {
            float k = need > 1e-6f ? thrust / need : 0.0f;
            cr *= k; cp *= k; cyw *= k;
        }
    }
    v->sat = fc_mixer_run(&v->mixer, cr, cp, cyw, thrust, out);
    v->thrust = thrust;
    for (int k = 0; k < v->mixer.n; k++) if (out[k] < v->idle) out[k] = v->idle;

    /* ---- spray: only in a mission, only on a spray leg ---- */
    v->spray_on = v->mode == FC_MODE_AUTO && spray_leg;
    float gs = sqrtf(in->vel.x*in->vel.x + in->vel.y*in->vel.y);
    v->pump = fc_spray_update(&v->spray, v->spray_on, gs, in->flow_lpm, dt);
    if (v->spray_on && v->spray.target_lpm > 0.1f && in->flow_lpm >= 0.5f * v->spray.target_lpm) {
        v->flow_ok_n = in->pos.x; v->flow_ok_e = in->pos.y;
    }
    /* spray off: the next spray leg starts no earlier than here */
    if (v->mode == FC_MODE_AUTO && !v->spray_on) { v->flow_ok_n = in->pos.x; v->flow_ok_e = in->pos.y; }
}
