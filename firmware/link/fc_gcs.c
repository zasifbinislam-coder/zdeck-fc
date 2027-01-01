#include "fc_gcs.h"
#include "../core/fc_survey.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define PEND_NONE 0
#define PEND_ARM 1
#define PEND_DISARM 2
#define PEND_MODE 3
#define PEND_TAKEOFF 4

static void out(fc_gcs *g, uint32_t id, const uint8_t *pl, int len)
{
    uint8_t f[FC_MAV_FRAME_MAX];
    int n = fc_mav_pack(&g->tx, id, pl, len, f);
    if (n > 0 && g->send) { g->send(g->ctx, f, n); g->tx_bytes += (unsigned)n; }
}

void fc_gcs_text(fc_gcs *g, int sev, const char *fmt, ...)
{
    mav_statustext m; memset(&m, 0, sizeof m);
    m.severity = (uint8_t)sev;
    va_list ap; va_start(ap, fmt);
    vsnprintf(m.text, sizeof m.text, fmt, ap);
    va_end(ap);
    uint8_t pl[64];
    out(g, MAV_ID_STATUSTEXT, pl, mav_enc_statustext(&m, pl));
}

void fc_gcs_init(fc_gcs *g, fc_vehicle *v, uint8_t sysid, fc_gcs_send_fn send, void *ctx)
{
    memset(g, 0, sizeof *g);
    g->tx.sysid = sysid; g->tx.compid = 1;
    g->send = send; g->ctx = ctx;
    fc_mav_rx_init(&g->rx);
    fc_params_bind(&g->params, v);
    g->param_next = -1;
    g->t_gcs = 1e6f;
    g->last_mode = -1;
}

void fc_gcs_set_origin(fc_gcs *g, double lat, double lon, double h)
{
    fc_geo_init(&g->origin, lat, lon, h);
    g->origin_ok = 1;
}

/* ---------------------------------------------------------------- small senders */

static void send_ack(fc_gcs *g, uint16_t cmd, uint8_t result)
{
    mav_command_ack a = {cmd, result, 0, 0, g->gcs_sys, g->gcs_comp};
    uint8_t pl[16];
    out(g, MAV_ID_COMMAND_ACK, pl, mav_enc_command_ack(&a, pl));
}

static void send_param(fc_gcs *g, int idx)
{
    mav_param_value m; memset(&m, 0, sizeof m);
    m.value = fc_param_get(&g->params, idx);
    m.count = (uint16_t)g->params.n; m.index = (uint16_t)idx; m.type = 9;   /* REAL32 */
    strncpy(m.id, g->params.def[idx].name, 16);
    uint8_t pl[32];
    out(g, MAV_ID_PARAM_VALUE, pl, mav_enc_param_value(&m, pl));
}

static void mission_ack(fc_gcs *g, uint8_t type, uint8_t mission_type)
{
    mav_mission_ack a = {g->gcs_sys, g->gcs_comp, type, mission_type};
    uint8_t pl[8];
    out(g, MAV_ID_MISSION_ACK, pl, mav_enc_mission_ack(&a, pl));
}

static void request_item(fc_gcs *g)
{
    mav_mission_request r = {(uint16_t)g->up_next, g->gcs_sys, g->gcs_comp, (uint8_t)g->up_type};
    uint8_t pl[8];
    out(g, MAV_ID_MISSION_REQUEST_INT, pl, mav_enc_mission_request_int(&r, pl));
    g->up_t = 0.0f;
}

/* ---------------------------------------------------------------- items <-> mission / fence */

static void to_global(const fc_gcs *g, float n, float e, int32_t *lat, int32_t *lon)
{
    double la, lo, h;
    fc_geo_from_ned(&g->origin, n, e, 0.0f, &la, &lo, &h);
    *lat = (int32_t)llround(la * 1e7); *lon = (int32_t)llround(lo * 1e7);
}

/* Item seq of the stored mission, generated from the waypoints: speed and spray changes become
 * DO_CHANGE_SPEED / DO_SPRAYER items before the waypoint they apply to. Returns the item count. */
static int mission_item_at(const fc_gcs *g, const fc_vehicle *v, int seq, mav_mission_item *it)
{
    const fc_mission *m = &v->mission;
    float speed = -1, photo = 0; int spray = -1, roi = 0, k = 0;
    for (int i = 0; i < m->count; i++) {
        const fc_wp *w = &m->wp[i];
        for (int step = 0; step < 5; step++) {
            mav_mission_item x; memset(&x, 0, sizeof x);
            x.frame = 2;  /* MAV_FRAME_MISSION */
            if (step == 0) { if (w->speed == speed) continue; speed = w->speed;
                             x.command = MAV_CMD_DO_CHANGE_SPEED; x.p1 = 1; x.p2 = speed; x.p3 = -1; }
            if (step == 1) { if (w->spray == spray) continue; spray = w->spray;
                             x.command = MAV_CMD_DO_SPRAYER; x.p1 = (float)spray; }
            if (step == 2) { if (w->roi == roi) continue; roi = w->roi;
                             x.command = roi ? MAV_CMD_DO_SET_ROI : MAV_CMD_DO_SET_ROI_NONE;
                             if (roi) { x.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
                                        to_global(g, m->roi[roi-1].n, m->roi[roi-1].e, &x.x, &x.y); } }
            if (step == 3) { if (w->photo == photo) continue; photo = w->photo;
                             x.command = MAV_CMD_DO_SET_CAM_TRIGG_DIST; x.p1 = photo; x.p3 = photo > 0.0f; }
            if (step == 4) { x.command = MAV_CMD_NAV_WAYPOINT;
                             x.frame = v->terrain_follow ? MAV_FRAME_GLOBAL_TERRAIN_ALT_INT : MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
                             to_global(g, w->n, w->e, &x.x, &x.y); x.z = w->alt; }
            if (k == seq && it) { x.seq = (uint16_t)seq; x.autocontinue = 1; *it = x; }
            k++;
        }
    }
    if (m->end != FC_END_HOME && m->count) {
        if (k == seq && it) {
            const fc_wp *w = &m->wp[m->count - 1];
            memset(it, 0, sizeof *it);
            it->seq = (uint16_t)seq; it->autocontinue = 1; it->command = m->end == FC_END_LAND ? MAV_CMD_NAV_LAND : MAV_CMD_NAV_LOITER_UNLIM;
            it->frame = v->terrain_follow ? MAV_FRAME_GLOBAL_TERRAIN_ALT_INT : MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
            if (m->end == FC_END_HOVER) it->z = w->alt;
            to_global(g, w->n, w->e, &it->x, &it->y);
        }
        k++;
    }
    return k;
}

static int fence_item_at(const fc_gcs *g, const fc_vehicle *v, int seq, mav_mission_item *it)
{
    const fc_fence *f = &v->fence;
    int k = 0;
    for (int p = -1; p < f->n_excl; p++) {
        const fc_poly *poly = p < 0 ? &f->incl : &f->excl[p];
        if (p < 0 && poly->n < 3) continue;
        for (int i = 0; i < poly->n; i++, k++) {
            if (k != seq || !it) continue;
            memset(it, 0, sizeof *it);
            it->seq = (uint16_t)seq; it->frame = MAV_FRAME_GLOBAL_INT; it->mission_type = MAV_MISSION_TYPE_FENCE;
            it->command = p < 0 ? MAV_CMD_FENCE_VERTEX_INCL : MAV_CMD_FENCE_VERTEX_EXCL;
            it->p1 = (float)poly->n;
            to_global(g, poly->v[i].n, poly->v[i].e, &it->x, &it->y);
        }
    }
    return k;
}

/* the altitude frame of a position item: 0, or a MAV_MISSION_* error. One kind per mission. */
static int take_frame(fc_gcs *g, int frame)
{
    int terrain;
    if (frame == MAV_FRAME_GLOBAL_RELATIVE_ALT || frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) terrain = 0;
    else if (frame == MAV_FRAME_GLOBAL_TERRAIN_ALT || frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT) terrain = 1;
    else return MAV_MISSION_UNSUPPORTED_FRAME;
    if (g->up_terrain >= 0 && g->up_terrain != terrain) return MAV_MISSION_UNSUPPORTED_FRAME;
    g->up_terrain = terrain;
    return 0;
}

static int add_wp(fc_gcs *g, float n, float e, float alt, int spray)
{
    fc_mission *m = &g->up_mission;
    if (!fc_mission_add(m, n, e, alt, g->up_speed, spray)) return MAV_MISSION_NO_SPACE;
    m->wp[m->count - 1].roi = g->up_roi; m->wp[m->count - 1].photo = g->up_photo;
    return 0;
}

/* one uploaded item into the temporary mission / fence; returns a MAV_MISSION_* result */
#define MAX_SPEED 15.0f                  /* m/s a ground station may ask for */

/* metres above home a mission may ask for; NaN fails */
static int height_ok(float alt) { return alt >= 0.5f && alt <= 120.0f; }

static int take_item(fc_gcs *g, const mav_mission_item *it)
{
    float n = 0, e = 0, d = 0;
    const int has_pos = it->x || it->y;
    if (has_pos || it->command == MAV_CMD_NAV_WAYPOINT || it->command >= MAV_CMD_FENCE_VERTEX_INCL)
        fc_geo_to_ned(&g->origin, it->x * 1e-7, it->y * 1e-7, g->origin.h0, &n, &e, &d);

    if (g->up_type == MAV_MISSION_TYPE_FENCE) {
        if (it->command != MAV_CMD_FENCE_VERTEX_INCL && it->command != MAV_CMD_FENCE_VERTEX_EXCL)
            return MAV_MISSION_UNSUPPORTED;
        fc_fence *f = &g->up_fence;
        int kind = it->command == MAV_CMD_FENCE_VERTEX_INCL ? 0 : 1;
        if (g->up_poly_left == 0) {                       /* first vertex of a new polygon */
            int cnt = (int)lroundf(it->p1);
            if (cnt < 3 || cnt > FC_POLY_MAX) return MAV_MISSION_NO_SPACE;
            if (kind == 0 && f->incl.n) return MAV_MISSION_UNSUPPORTED;      /* one allowed area */
            if (kind == 1 && f->n_excl >= FC_FENCE_MAX_EXCL) return MAV_MISSION_NO_SPACE;
            if (kind == 1) f->excl[f->n_excl++].n = 0;
            g->up_poly_left = cnt; g->up_poly_kind = kind;
        } else if (kind != g->up_poly_kind) {
            return MAV_MISSION_ERROR;                     /* polygon cut short */
        }
        fc_poly_add(kind == 0 ? &f->incl : &f->excl[f->n_excl - 1], n, e);
        g->up_poly_left--;
        return MAV_MISSION_ACCEPTED;
    }

    switch (it->command) {
    case MAV_CMD_NAV_WAYPOINT: {
        if (g->up_mission.end != FC_END_HOME) return MAV_MISSION_UNSUPPORTED;   /* flying on after the end */
        int bad = take_frame(g, it->frame);
        if (!bad && !height_ok(it->z)) bad = MAV_MISSION_UNSUPPORTED;
        return bad ? bad : add_wp(g, n, e, it->z, g->up_spray);
    }
    case MAV_CMD_DO_CHANGE_SPEED:
        if (it->p2 > 0.0f && it->p2 <= MAX_SPEED) g->up_speed = it->p2;
        return MAV_MISSION_ACCEPTED;
    case MAV_CMD_DO_SPRAYER:
        g->up_spray = it->p1 > 0.5f;
        return MAV_MISSION_ACCEPTED;
    case MAV_CMD_NAV_TAKEOFF: case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return MAV_MISSION_ACCEPTED;
    case MAV_CMD_NAV_LAND: {
        fc_mission *m = &g->up_mission;
        if (m->end != FC_END_HOME) return MAV_MISSION_ACCEPTED;      /* it never gets to a second end */
        if (m->count && has_pos) {
            fc_wp last = m->wp[m->count - 1];
            if (hypotf(n - last.n, e - last.e) > m->accept &&    /* go there first, at the same height */
                add_wp(g, n, e, last.alt, 0)) return MAV_MISSION_NO_SPACE;
        }
        m->end = FC_END_LAND;
        return MAV_MISSION_ACCEPTED;
    }
    case MAV_CMD_NAV_LOITER_UNLIM: {
        fc_mission *m = &g->up_mission;
        if (m->end != FC_END_HOME) return MAV_MISSION_ACCEPTED;
        if (has_pos) {
            int bad = take_frame(g, it->frame);
            if (bad) return bad;
            if (!height_ok(it->z)) return MAV_MISSION_UNSUPPORTED;
            const fc_wp *l = m->count ? &m->wp[m->count - 1] : 0;
            if ((!l || hypotf(n - l->n, e - l->e) > m->accept || fabsf(it->z - l->alt) > 0.1f) &&
                add_wp(g, n, e, it->z, 0)) return MAV_MISSION_NO_SPACE;
        }
        m->end = FC_END_HOVER;
        return MAV_MISSION_ACCEPTED;
    }
    case MAV_CMD_DO_SET_ROI: case MAV_CMD_DO_SET_ROI_LOCATION:
        g->up_roi = has_pos ? fc_mission_add_roi(&g->up_mission, n, e) : 0;
        return has_pos && !g->up_roi ? MAV_MISSION_NO_SPACE : MAV_MISSION_ACCEPTED;
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
        if (!(it->p1 >= 0.0f && it->p1 <= 1000.0f)) return MAV_MISSION_UNSUPPORTED;      /* also NaN */
        g->up_photo = it->p1;
        return MAV_MISSION_ACCEPTED;
    case MAV_CMD_DO_SET_ROI_NONE:
        g->up_roi = 0;
        return MAV_MISSION_ACCEPTED;
    default:
        return MAV_MISSION_UNSUPPORTED;
    }
}

static void upload_done(fc_gcs *g, fc_vehicle *v)
{
    g->up_active = 0;
    if (g->up_type == MAV_MISSION_TYPE_FENCE) {
        fc_fence *f = &g->up_fence;
        int ok = g->up_poly_left == 0 && (f->incl.n == 0 || fc_poly_valid(&f->incl));
        for (int i = 0; i < f->n_excl; i++) ok &= fc_poly_valid(&f->excl[i]);
        if (!ok) { mission_ack(g, MAV_MISSION_ERROR, MAV_MISSION_TYPE_FENCE); fc_gcs_text(g, MAV_SEVERITY_WARNING, "Fence rejected: bad polygon"); return; }
        v->fence.incl = f->incl;
        memcpy(v->fence.excl, f->excl, sizeof f->excl);
        v->fence.n_excl = f->n_excl;
        mission_ack(g, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_FENCE);
        fc_gcs_text(g, MAV_SEVERITY_INFO, "Fence: %d corners, %d no-fly areas", f->incl.n, f->n_excl);
        return;
    }
    if (v->armed && v->mode == FC_MODE_AUTO) {            /* never swap a mission being flown */
        mission_ack(g, MAV_MISSION_DENIED, MAV_MISSION_TYPE_MISSION);
        return;
    }
    fc_mission *m = &v->mission;
    fc_mission_clear(m);
    for (int i = 0; i < g->up_mission.count; i++) {
        const fc_wp *w = &g->up_mission.wp[i];
        if (fc_mission_add(m, w->n, w->e, w->alt, w->speed, w->spray)) m->wp[m->count - 1] = *w;
    }
    m->end = g->up_mission.end;
    memcpy(m->roi, g->up_mission.roi, sizeof m->roi); m->n_roi = g->up_mission.n_roi;
    if (g->up_terrain >= 0) v->terrain_follow = g->up_terrain;
    mission_ack(g, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION);
    fc_gcs_text(g, MAV_SEVERITY_INFO, "Mission: %d waypoints%s", m->count, v->terrain_follow ? ", terrain following" : "");
}

static void upload_start(fc_gcs *g, const fc_vehicle *v, const mav_mission_count *c)
{
    if (c->mission_type != MAV_MISSION_TYPE_MISSION && c->mission_type != MAV_MISSION_TYPE_FENCE) {
        mission_ack(g, MAV_MISSION_UNSUPPORTED, c->mission_type); return;
    }
    if (!g->origin_ok) { mission_ack(g, MAV_MISSION_DENIED, c->mission_type); fc_gcs_text(g, MAV_SEVERITY_WARNING, "No position origin yet"); return; }
    if (c->mission_type == MAV_MISSION_TYPE_MISSION && c->count > 3 * FC_MAX_WP) {
        mission_ack(g, MAV_MISSION_NO_SPACE, c->mission_type); return;
    }
    g->up_type = c->mission_type; g->up_count = c->count; g->up_next = 0; g->up_tries = 0;
    fc_mission_init(&g->up_mission);
    memset(&g->up_fence, 0, sizeof g->up_fence);
    g->up_speed = v->mission.count ? v->mission.wp[0].speed : 5.0f;
    g->up_spray = 0; g->up_roi = 0; g->up_photo = 0; g->up_terrain = -1; g->up_poly_left = 0;
    if (c->count == 0) { g->up_active = 1; upload_done(g, (fc_vehicle *)v); return; }
    g->up_active = 1;
    request_item(g);
}

/* ---------------------------------------------------------------- commands */

static void set_mode_req(fc_gcs *g, fc_vehicle *v, int mode, uint16_t cmd)
{
    if (mode < 0 || mode > FC_MODE_AUTO) { if (cmd) send_ack(g, cmd, MAV_RESULT_DENIED); return; }
    v->gcs_mode = mode;
    v->gcs_hold = mode == FC_MODE_LOITER;                 /* Loiter asked for again: stop here */
    g->pend_cmd = cmd; g->pend_mode = mode; g->pend_wait = PEND_MODE; g->pend_age = 0;
}

static void command(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const mav_command_long *c)
{
    switch (c->command) {
    case MAV_CMD_COMPONENT_ARM_DISARM:
        if (c->p[0] > 0.5f) { v->gcs_arm = 1; g->pend_wait = PEND_ARM; }
        else { v->gcs_arm = fabsf(c->p[1] - 21196.0f) < 0.5f ? -2 : -1; g->pend_wait = PEND_DISARM; }
        g->pend_cmd = c->command; g->pend_age = 0;
        return;
    case MAV_CMD_DO_SET_MODE:     set_mode_req(g, v, (int)lroundf(c->p[1]), c->command); return;
    case MAV_CMD_NAV_RETURN_TO_LAUNCH: set_mode_req(g, v, FC_MODE_RTL, c->command); return;
    case MAV_CMD_NAV_LAND:        set_mode_req(g, v, FC_MODE_LAND, c->command); return;
    case MAV_CMD_MISSION_START:   set_mode_req(g, v, FC_MODE_AUTO, c->command); return;
    case MAV_CMD_DO_PAUSE_CONTINUE: {
        int go = c->p[0] > 0.5f;
        /* in the air only, and "go on" needs something that was interrupted */
        if (!v->armed || v->landed || (go && !v->mission.resume_valid && v->mode != FC_MODE_AUTO)) {
            send_ack(g, c->command, MAV_RESULT_DENIED);
            return;
        }
        set_mode_req(g, v, go ? FC_MODE_AUTO : FC_MODE_LOITER, c->command);
        return;
    }
    case MAV_CMD_NAV_TAKEOFF:
        if (!v->armed || !v->landed || !(c->p[6] > 0.5f && c->p[6] < 100.0f)) { send_ack(g, c->command, MAV_RESULT_DENIED); return; }
        v->gcs_takeoff = c->p[6];
        g->pend_cmd = c->command; g->pend_wait = PEND_TAKEOFF; g->pend_age = 0;
        return;
    case MAV_CMD_DO_FENCE_ENABLE:
        if (c->p[0] > 0.5f) {
            unsigned en = FC_FENCE_ALT | (v->fence.incl.n >= 3 || v->fence.n_excl ? FC_FENCE_POLY : 0);
            if (v->armed && in->gnss_ok &&
                fc_fence_breach(&v->fence, v->home, in->pos.x, in->pos.y, -in->pos.z) & en) {
                send_ack(g, c->command, MAV_RESULT_DENIED);                  /* would breach at once */
                return;
            }
            v->fence.enable = en;
        } else {
            v->fence.enable = 0;
        }
        send_ack(g, c->command, MAV_RESULT_ACCEPTED);
        return;
    case MAV_CMD_USER_1: {                                /* spray lanes over the fence polygon */
        if (v->armed && v->mode == FC_MODE_AUTO) { send_ack(g, c->command, MAV_RESULT_DENIED); return; }
        fc_survey_cfg cfg; fc_survey_defaults(&cfg);
        /* zero or NaN means "default"; anything else must be a value the aircraft can fly */
        if ((c->p[0] > 0.5f && !(c->p[0] >= 1.0f && c->p[0] <= 15.0f)) ||
            isinf(c->p[1]) || fabsf(c->p[1]) > 360.0f ||
            (c->p[2] > 0.5f && !height_ok(c->p[2])) ||
            (c->p[3] > 0.5f && !(c->p[3] <= MAX_SPEED))) { send_ack(g, c->command, MAV_RESULT_DENIED); return; }
        if (v->fence.incl.n < 3) { send_ack(g, c->command, MAV_RESULT_FAILED); fc_gcs_text(g, MAV_SEVERITY_WARNING, "Plan: upload a fence polygon (the field) first"); return; }
        if (c->p[0] > 0.5f) cfg.swath = c->p[0];
        if (!isnan(c->p[1])) cfg.heading_deg = c->p[1];
        if (c->p[2] > 0.5f) cfg.alt = c->p[2];
        if (c->p[3] > 0.5f) cfg.speed = c->p[3];
        fc_survey_info info;
        fc_mission_clear(&v->mission);
        int r = fc_survey_poly(&v->mission, &v->fence.incl, v->fence.excl, v->fence.n_excl, &cfg, in->pos.x, in->pos.y, &info);
        if (r <= 0) { fc_mission_clear(&v->mission); send_ack(g, c->command, MAV_RESULT_FAILED); fc_gcs_text(g, MAV_SEVERITY_WARNING, "Plan failed (%d)", r); return; }
        v->spray.swath = cfg.swath;
        send_ack(g, c->command, MAV_RESULT_ACCEPTED);
        fc_gcs_text(g, MAV_SEVERITY_INFO, "Plan: %d lanes, %d cells, %.0f m spraying", info.lanes, info.cells, info.spray_m);
        return;
    }
    default:
        send_ack(g, c->command, MAV_RESULT_UNSUPPORTED);
    }
}

/* "Fly here": checked against the fence now, then flown in Loiter */
static void command_int(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const mav_command_int *c)
{
    if (c->command != MAV_CMD_DO_REPOSITION ||
        (c->frame != MAV_FRAME_GLOBAL_RELATIVE_ALT && c->frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)) {
        send_ack(g, c->command, MAV_RESULT_UNSUPPORTED);
        return;
    }
    const char *no = 0;
    float n = 0, e = 0, d = 0;
    if (!v->armed || v->landed || !g->origin_ok || !v->home_valid || !in->gnss_ok) no = "not flying with a position";
    else if (v->mode != FC_MODE_LOITER && !((unsigned)c->p[1] & 1u)) no = "not in Loiter";   /* may not change mode */
    else if (!(c->z >= 1.0f && c->z < 100.0f)) no = "height";
    else {
        fc_geo_to_ned(&g->origin, c->x * 1e-7, c->y * 1e-7, g->origin.h0, &n, &e, &d);
        if (!(hypotf(n - in->pos.x, e - in->pos.y) <= FC_GCS_GOTO_MAX)) no = "too far";
        else if (!fc_fence_line_ok(&v->fence, v->home, in->pos.x, in->pos.y, n, e)) no = "fence in the way";
        else if ((v->fence.enable & FC_FENCE_ALT) && c->z > v->fence.max_alt - v->fence.margin) no = "above the ceiling";
    }
    if (no) {
        send_ack(g, c->command, MAV_RESULT_DENIED);
        fc_gcs_text(g, MAV_SEVERITY_WARNING, "Fly here refused: %s", no);
        return;
    }
    set_mode_req(g, v, FC_MODE_LOITER, c->command);
    v->gcs_hold = 0;                                      /* a new target on the way: no stop in between */
    v->gcs_goto = 1;
    v->gcs_goto_n = n; v->gcs_goto_e = e; v->gcs_goto_alt = c->z - v->home.z;
}

/* ---------------------------------------------------------------- receive */

static void handle(fc_gcs *g, fc_vehicle *v, const fc_inputs *in)
{
    const fc_mav_rx *r = &g->rx;
    const uint8_t *p = r->payload;
    g->rx_msgs++;
    if (r->msgid == MAV_ID_HEARTBEAT) {
        g->gcs_sys = r->sysid; g->gcs_comp = r->compid; g->t_gcs = 0.0f;
        return;
    }
    /* everything else must be addressed to us (or broadcast) */
    uint8_t tsys = 0;
    switch (r->msgid) {
    case MAV_ID_COMMAND_LONG: case MAV_ID_COMMAND_INT: tsys = p[30]; break;
    case MAV_ID_SET_MODE: tsys = p[4]; break;
    case MAV_ID_PARAM_REQUEST_READ: tsys = p[2]; break;
    case MAV_ID_PARAM_REQUEST_LIST: tsys = p[0]; break;
    case MAV_ID_PARAM_SET: tsys = p[4]; break;
    case MAV_ID_MISSION_COUNT: case MAV_ID_MISSION_REQUEST: case MAV_ID_MISSION_REQUEST_INT: tsys = p[2]; break;
    case MAV_ID_MISSION_ITEM_INT: tsys = p[32]; break;
    case MAV_ID_MISSION_REQUEST_LIST: case MAV_ID_MISSION_CLEAR_ALL: case MAV_ID_MISSION_ACK: tsys = p[0]; break;
    default: return;
    }
    if (tsys != 0 && tsys != g->tx.sysid) return;
    g->gcs_sys = r->sysid; g->gcs_comp = r->compid;

    switch (r->msgid) {
    case MAV_ID_COMMAND_INT: { mav_command_int c; mav_dec_command_int(p, &c); command_int(g, v, in, &c); break; }
    case MAV_ID_COMMAND_LONG: { mav_command_long c; mav_dec_command_long(p, &c); command(g, v, in, &c); break; }
    case MAV_ID_SET_MODE: { mav_set_mode m; mav_dec_set_mode(p, &m); set_mode_req(g, v, (int)m.custom_mode, 0); break; }
    case MAV_ID_PARAM_REQUEST_LIST: g->param_next = 0; break;
    case MAV_ID_PARAM_REQUEST_READ: {
        mav_param_request_read m; mav_dec_param_request_read(p, &m);
        int i = m.index >= 0 ? m.index : fc_param_find(&g->params, m.id);
        if (i >= 0 && i < g->params.n) send_param(g, i);
        break;
    }
    case MAV_ID_PARAM_SET: {
        mav_param_set m; mav_dec_param_set(p, &m);
        int i = fc_param_find(&g->params, m.id);
        if (i < 0) break;                                 /* unknown: no reply (protocol) */
        if (fc_param_set(&g->params, i, m.value)) g->param_changes++;
        else
            fc_gcs_text(g, MAV_SEVERITY_WARNING, "%s: %g out of range %g..%g", g->params.def[i].name,
                        (double)m.value, (double)g->params.def[i].min, (double)g->params.def[i].max);
        send_param(g, i);                                 /* the value now in force */
        break;
    }
    case MAV_ID_MISSION_COUNT: { mav_mission_count c; mav_dec_mission_count(p, &c); upload_start(g, v, &c); break; }
    case MAV_ID_MISSION_ITEM_INT: {
        mav_mission_item it; mav_dec_mission_item(p, &it);
        if (!g->up_active || it.mission_type != g->up_type) break;
        if (it.seq != g->up_next) { if (it.seq < g->up_next) break; request_item(g); break; }  /* resend ours */
        int res = take_item(g, &it);
        if (res != MAV_MISSION_ACCEPTED) { g->up_active = 0; mission_ack(g, (uint8_t)res, (uint8_t)g->up_type); break; }
        g->up_next++; g->up_tries = 0;
        if (g->up_next >= g->up_count) upload_done(g, v); else request_item(g);
        break;
    }
    case MAV_ID_MISSION_REQUEST_LIST: {
        uint8_t ts, tc, type; mav_dec_mission_list(p, &ts, &tc, &type);
        int n = type == MAV_MISSION_TYPE_FENCE ? fence_item_at(g, v, -1, 0) : mission_item_at(g, v, -1, 0);
        mav_mission_count c = {(uint16_t)n, g->gcs_sys, g->gcs_comp, type};
        uint8_t pl[8];
        out(g, MAV_ID_MISSION_COUNT, pl, mav_enc_mission_count(&c, pl));
        break;
    }
    case MAV_ID_MISSION_REQUEST: case MAV_ID_MISSION_REQUEST_INT: {
        mav_mission_request q; mav_dec_mission_request(p, &q);
        mav_mission_item it;
        int n = q.mission_type == MAV_MISSION_TYPE_FENCE ? fence_item_at(g, v, q.seq, &it) : mission_item_at(g, v, q.seq, &it);
        if (q.seq >= n) { mission_ack(g, MAV_MISSION_INVALID_SEQUENCE, q.mission_type); break; }
        it.tsys = g->gcs_sys; it.tcomp = g->gcs_comp; it.mission_type = q.mission_type;
        uint8_t pl[40];
        out(g, MAV_ID_MISSION_ITEM_INT, pl, mav_enc_mission_item(&it, pl));
        break;
    }
    case MAV_ID_MISSION_CLEAR_ALL: {
        uint8_t ts, tc, type; mav_dec_mission_list(p, &ts, &tc, &type);
        if (type == MAV_MISSION_TYPE_FENCE) {
            v->fence.incl.n = 0; v->fence.n_excl = 0; v->fence.enable &= ~FC_FENCE_POLY;
        } else if (v->armed && v->mode == FC_MODE_AUTO) {
            mission_ack(g, MAV_MISSION_DENIED, type); break;
        } else {
            fc_mission_clear(&v->mission);
        }
        mission_ack(g, MAV_MISSION_ACCEPTED, type);
        break;
    }
    default: break;
    }
}

void fc_gcs_receive(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const uint8_t *buf, int n)
{
    for (int i = 0; i < n; i++) if (fc_mav_parse(&g->rx, buf[i])) handle(g, v, in);
}

/* ---------------------------------------------------------------- periodic */

static const char *fs_name(unsigned bit)
{
    switch (bit) {
    case FC_FS_RC: return "RC lost"; case FC_FS_GNSS: return "position lost";
    case FC_FS_BATT_LOW: return "battery low"; case FC_FS_BATT_CRIT: return "battery critical";
    case FC_FS_TANK: return "tank empty"; case FC_FS_VIBE: return "vibration";
    case FC_FS_RADAR: return "radar lost"; case FC_FS_FENCE: return "fence breach";
    }
    return "?";
}

static void prearm_text(fc_gcs *g, unsigned f)
{
    static const char *why[] = {"no RC", "throttle not low", "sensors", "no position", "battery", "not level", "mode", "fence"};
    char s[50] = "Arm refused:"; size_t l = strlen(s);
    for (int b = 0; b < 8; b++)
        if (f & (1u << b)) l += (size_t)snprintf(s + l, sizeof s - l, " %s", why[b]);
    fc_gcs_text(g, MAV_SEVERITY_WARNING, "%s", s);
}

static int due(float *next, float t, float period)
{
    if (t < *next) return 0;
    *next = t + period;
    return 1;
}

void fc_gcs_update(fc_gcs *g, fc_vehicle *v, const fc_inputs *in, const fc_gcs_sensors *s, float dt)
{
    uint8_t pl[64];
    g->t += dt; g->t_gcs += dt;
    const float alt = -in->pos.z, home_alt = -v->home.z;
    const uint32_t ms = (uint32_t)(s->time_us / 1000u);

    /* results of commands: decided on the second update after the request, so the vehicle has
     * run at least once in between whatever order the caller uses */
    if (g->pend_wait && ++g->pend_age >= 2) {
        uint8_t r = MAV_RESULT_ACCEPTED;
        switch (g->pend_wait) {
        case PEND_ARM:     if (!v->armed) { r = MAV_RESULT_FAILED; prearm_text(g, v->prearm_fail); } break;
        case PEND_DISARM:  if (v->armed) r = MAV_RESULT_DENIED; break;
        case PEND_MODE:    if ((int)v->mode != g->pend_mode) r = MAV_RESULT_DENIED; break;
        case PEND_TAKEOFF: if (v->landed) r = MAV_RESULT_FAILED; break;
        }
        if (g->pend_cmd) send_ack(g, (uint16_t)g->pend_cmd, r);
        if (g->pend_wait == PEND_MODE && r != MAV_RESULT_ACCEPTED)
            fc_gcs_text(g, MAV_SEVERITY_WARNING, "Mode %s refused", fc_mode_name((fc_mode)g->pend_mode));
        g->pend_wait = PEND_NONE; g->pend_cmd = 0; g->pend_age = 0;
    }

    /* events */
    if ((int)v->mode != g->last_mode && v->armed) fc_gcs_text(g, MAV_SEVERITY_INFO, "Mode %s", fc_mode_name(v->mode));
    if (v->armed != g->last_armed) fc_gcs_text(g, MAV_SEVERITY_INFO, v->armed ? "Armed" : "Disarmed");
    unsigned new_fs = v->failsafe & ~g->last_fs;
    for (unsigned b = 1; b <= FC_FS_FENCE; b <<= 1)
        if (new_fs & b) fc_gcs_text(g, MAV_SEVERITY_CRITICAL, "Failsafe: %s -> %s", fs_name(b), fc_mode_name(v->mode));
    if (v->mission.done && !g->last_done) {
        if (v->photos) fc_gcs_text(g, MAV_SEVERITY_INFO, "Mission complete, %u photos", v->photos);
        else fc_gcs_text(g, MAV_SEVERITY_INFO, "Mission complete");
    }
    g->last_mode = (int)v->mode; g->last_armed = v->armed; g->last_fs = v->failsafe; g->last_done = v->mission.done;

    /* upload: re-ask for the missing item, give up after 5 tries */
    if (g->up_active) {
        g->up_t += dt;
        if (g->up_t > 1.0f) {
            if (++g->up_tries > 5) { g->up_active = 0; fc_gcs_text(g, MAV_SEVERITY_WARNING, "Upload timed out"); }
            else request_item(g);
        }
    }

    /* parameter list: a few per call so the link is not flooded */
    for (int k = 0; k < 4 && g->param_next >= 0; k++) {
        send_param(g, g->param_next++);
        if (g->param_next >= g->params.n) g->param_next = -1;
    }

    /* ---- telemetry ---- */
    if (due(&g->next_1hz, g->t, 1.0f)) {
        mav_heartbeat hb = {(uint32_t)v->mode, 2 /* quadrotor */, 0 /* generic */, 1 /* custom mode */, 3 /* standby */};
        hb.base_mode |= v->armed ? 128 : 0;
        hb.base_mode |= v->mode == FC_MODE_STABILIZE ? 64 | 16 : (v->mode == FC_MODE_AUTO ? 4 | 16 : 8 | 16);
        if (v->armed) hb.system_status = v->failsafe ? 5 /* critical */ : 4 /* active */;
        out(g, MAV_ID_HEARTBEAT, pl, mav_enc_heartbeat(&hb, pl));

        mav_sys_status ss; memset(&ss, 0, sizeof ss);
        uint32_t sens = 1 | 2 | 8 | 32 | 0x10000 /* rc */ | 0x200000 /* ahrs */;
        ss.present = ss.enabled = sens;
        ss.health = (in->sensors_ok ? (1 | 2 | 8 | 0x200000) : 0) | (in->gnss_ok ? 32 : 0) | (in->rc_ok ? 0x10000 : 0);
        ss.voltage_mv = (uint16_t)(in->batt_v * 1000.0f);
        ss.current_ca = s->batt_a < 0 ? -1 : (int16_t)(s->batt_a * 100.0f);
        ss.remaining = -1;
        out(g, MAV_ID_SYS_STATUS, pl, mav_enc_sys_status(&ss, pl));

        mav_ext_state es = {0, (uint8_t)(!v->armed || v->landed ? 1 : (v->mode == FC_MODE_LAND || v->rtl_phase == 2 ? 4 : 2))};
        out(g, MAV_ID_EXTENDED_SYS_STATE, pl, mav_enc_ext_state(&es, pl));

        mav_mission_current mc = {(uint16_t)v->mission.idx, (uint16_t)v->mission.count, 0, 0};
        out(g, MAV_ID_MISSION_CURRENT, pl, mav_enc_mission_current(&mc, pl));
    }
    if (due(&g->next_att, g->t, 0.1f)) {
        mav_attitude a; a.time_ms = ms;
        fc_quat_to_euler(in->q, &a.roll, &a.pitch, &a.yaw);
        a.p = in->gyro.x; a.q = in->gyro.y; a.r = in->gyro.z;
        out(g, MAV_ID_ATTITUDE, pl, mav_enc_attitude(&a, pl));
    }
    if (g->origin_ok && due(&g->next_pos, g->t, 0.2f)) {
        float r, p, y;
        fc_quat_to_euler(in->q, &r, &p, &y);
        mav_global_pos gp; gp.time_ms = ms;
        to_global(g, in->pos.x, in->pos.y, &gp.lat, &gp.lon);
        gp.alt_mm = (int32_t)((g->origin.h0 + alt) * 1000.0);
        gp.rel_alt_mm = (int32_t)((alt - home_alt) * 1000.0f);
        gp.vx = (int16_t)(in->vel.x * 100.0f); gp.vy = (int16_t)(in->vel.y * 100.0f); gp.vz = (int16_t)(in->vel.z * 100.0f);
        gp.hdg_cdeg = (uint16_t)(fmodf(y * 5729.578f + 36000.0f, 36000.0f));
        out(g, MAV_ID_GLOBAL_POSITION_INT, pl, mav_enc_global_pos(&gp, pl));
    }
    if (due(&g->next_hud, g->t, 0.25f)) {
        float r, p, y;
        fc_quat_to_euler(in->q, &r, &p, &y);
        mav_vfr_hud h;
        h.groundspeed = sqrtf(in->vel.x*in->vel.x + in->vel.y*in->vel.y); h.airspeed = h.groundspeed;
        h.alt = alt - home_alt; h.climb = -in->vel.z;
        h.heading = (int16_t)fmodf(y * 57.29578f + 360.0f, 360.0f);
        h.throttle = (uint16_t)(v->thrust * 100.0f);
        out(g, MAV_ID_VFR_HUD, pl, mav_enc_vfr_hud(&h, pl));
    }
    if (due(&g->next_gps, g->t, 0.5f)) {
        mav_gps_raw r; memset(&r, 0, sizeof r);
        r.time_us = s->time_us; r.fix_type = s->fix_type; r.sats = s->sats;
        r.lat = (int32_t)llround(s->lat * 1e7); r.lon = (int32_t)llround(s->lon * 1e7);
        r.alt_mm = (int32_t)(s->h_msl * 1000.0f);
        r.eph = r.epv = 65535; r.cog_cdeg = 65535;
        r.vel_cms = (uint16_t)(sqrtf(in->vel.x*in->vel.x + in->vel.y*in->vel.y) * 100.0f);
        r.h_acc_mm = (uint32_t)(s->h_acc * 1000.0f); r.v_acc_mm = (uint32_t)(s->v_acc * 1000.0f);
        r.vel_acc_mms = (uint32_t)(s->vel_acc * 1000.0f);
        out(g, MAV_ID_GPS_RAW_INT, pl, mav_enc_gps_raw(&r, pl));
    }
    if (fc_terrain_ok(&v->terrain) && due(&g->next_rng, g->t, 0.2f)) {
        mav_distance d = {ms, (uint16_t)(v->terrain.min_range * 100.0f), (uint16_t)(v->terrain.max_range * 100.0f),
                          (uint16_t)(v->terrain.agl * 100.0f), 3 /* radar */, 0, 25 /* down */, 0, 100};
        out(g, MAV_ID_DISTANCE_SENSOR, pl, mav_enc_distance(&d, pl));
    }
    if (g->origin_ok && v->home_valid && due(&g->next_home, g->t, 5.0f)) {
        mav_home h; memset(&h, 0, sizeof h);
        to_global(g, v->home.x, v->home.y, &h.lat, &h.lon);
        h.alt_mm = (int32_t)((g->origin.h0 + home_alt) * 1000.0);
        h.x = v->home.x; h.y = v->home.y; h.z = v->home.z;
        out(g, MAV_ID_HOME_POSITION, pl, mav_enc_home(&h, pl));
    }
}
