#include "fc_mavlink.h"
#include <string.h>

/* ---- CRC and message table ---- */

static uint16_t crc_acc(uint8_t b, uint16_t crc)
{
    uint8_t t = (uint8_t)(b ^ (uint8_t)(crc & 0xFF));
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

uint16_t fc_mav_crc(const uint8_t *buf, int len, uint16_t crc)
{
    for (int i = 0; i < len; i++) crc = crc_acc(buf[i], crc);
    return crc;
}

static const struct { uint32_t id; uint8_t extra, len; } msgs[] = {
    {MAV_ID_HEARTBEAT, 50, 9},            {MAV_ID_SYS_STATUS, 124, 43},
    {MAV_ID_SET_MODE, 89, 6},             {MAV_ID_PARAM_REQUEST_READ, 214, 20},
    {MAV_ID_PARAM_REQUEST_LIST, 159, 2},  {MAV_ID_PARAM_VALUE, 220, 25},
    {MAV_ID_PARAM_SET, 168, 23},          {MAV_ID_GPS_RAW_INT, 24, 52},
    {MAV_ID_ATTITUDE, 39, 28},            {MAV_ID_GLOBAL_POSITION_INT, 104, 28},
    {MAV_ID_MISSION_REQUEST, 230, 5},     {MAV_ID_MISSION_SET_CURRENT, 28, 4},
    {MAV_ID_MISSION_CURRENT, 28, 6},      {MAV_ID_MISSION_REQUEST_LIST, 132, 3},
    {MAV_ID_MISSION_COUNT, 221, 5},       {MAV_ID_MISSION_CLEAR_ALL, 232, 3},
    {MAV_ID_MISSION_ACK, 153, 4},         {MAV_ID_MISSION_REQUEST_INT, 196, 5},
    {MAV_ID_MISSION_ITEM_INT, 38, 38},    {MAV_ID_VFR_HUD, 20, 20},
    {MAV_ID_COMMAND_INT, 158, 35},
    {MAV_ID_COMMAND_LONG, 152, 33},       {MAV_ID_COMMAND_ACK, 143, 10},
    {MAV_ID_DISTANCE_SENSOR, 85, 39},     {MAV_ID_HOME_POSITION, 104, 60},
    {MAV_ID_EXTENDED_SYS_STATE, 130, 2},  {MAV_ID_STATUSTEXT, 83, 54},
};

int fc_mav_msg_info(uint32_t id, uint8_t *extra, uint8_t *len)
{
    for (unsigned i = 0; i < sizeof msgs / sizeof msgs[0]; i++)
        if (msgs[i].id == id) { *extra = msgs[i].extra; *len = msgs[i].len; return 1; }
    return 0;
}

int fc_mav_pack(fc_mav_tx *t, uint32_t msgid, const uint8_t *payload, int len, uint8_t *out)
{
    uint8_t extra, full;
    if (!fc_mav_msg_info(msgid, &extra, &full) || len > FC_MAV_MAX_LEN) return 0;
    while (len > 1 && payload[len - 1] == 0) len--;          /* v2: trailing zeros are not sent */
    out[0] = FC_MAV_STX_V2; out[1] = (uint8_t)len; out[2] = 0; out[3] = 0;
    out[4] = t->seq++; out[5] = t->sysid; out[6] = t->compid;
    out[7] = (uint8_t)msgid; out[8] = (uint8_t)(msgid >> 8); out[9] = (uint8_t)(msgid >> 16);
    memcpy(out + 10, payload, (size_t)len);
    uint16_t crc = fc_mav_crc(out + 1, 9 + len, 0xFFFF);
    crc = crc_acc(extra, crc);
    out[10 + len] = (uint8_t)crc; out[11 + len] = (uint8_t)(crc >> 8);
    return 12 + len;
}

/* ---- parser ---- */

enum { S_IDLE, S_HDR, S_PAYLOAD, S_CRC1, S_CRC2, S_SIG };

void fc_mav_rx_init(fc_mav_rx *r)
{
    memset(r, 0, sizeof *r);
}

int fc_mav_parse(fc_mav_rx *r, uint8_t b)
{
    switch (r->state) {
    case S_IDLE:
        if (b == FC_MAV_STX_V2 || b == FC_MAV_STX_V1) {
            r->v2 = b == FC_MAV_STX_V2; r->hdr[0] = b; r->idx = 1; r->state = S_HDR;
        }
        return 0;
    case S_HDR:
        r->hdr[r->idx++] = b;
        if (r->idx == (r->v2 ? 10 : 6)) {
            r->len = r->hdr[1];
            if (r->v2 && (r->hdr[2] & ~1u)) { r->state = S_IDLE; return 0; }  /* unknown incompat flag */
            r->idx = 0;
            r->state = r->len ? S_PAYLOAD : S_CRC1;
        }
        return 0;
    case S_PAYLOAD:
        r->payload[r->idx++] = b;
        if (r->idx == r->len) r->state = S_CRC1;
        return 0;
    case S_CRC1:
        r->crc_lo = b; r->state = S_CRC2;
        return 0;
    case S_CRC2: {
        uint16_t got = (uint16_t)(r->crc_lo | (b << 8));
        int hl = r->v2 ? 10 : 6;
        uint32_t id = r->v2 ? (uint32_t)r->hdr[7] | ((uint32_t)r->hdr[8] << 8) | ((uint32_t)r->hdr[9] << 16)
                            : r->hdr[5];
        int is_signed = r->v2 && (r->hdr[2] & 1u);
        r->state = is_signed ? S_SIG : S_IDLE; r->idx = 0;
        uint8_t extra, full, frame[10 + FC_MAV_MAX_LEN];
        if (!fc_mav_msg_info(id, &extra, &full)) { r->unknown++; return 0; }
        memcpy(frame, r->hdr, (size_t)hl);
        memcpy(frame + hl, r->payload, r->len);
        uint16_t crc = crc_acc(extra, fc_mav_crc(frame + 1, hl - 1 + r->len, 0xFFFF));
        if (crc != got) { r->bad_crc++; return 0; }
        if (is_signed) { r->signed_dropped++; return 0; }      /* cannot check the signature */
        if (r->len < full) memset(r->payload + r->len, 0, (size_t)(full - r->len));
        r->msgid = id;
        r->seq = r->v2 ? r->hdr[4] : r->hdr[2];
        r->sysid = r->v2 ? r->hdr[5] : r->hdr[3];
        r->compid = r->v2 ? r->hdr[6] : r->hdr[4];
        r->good++;
        return 1;
    }
    case S_SIG:
        if (++r->idx == 13) r->state = S_IDLE;
        return 0;
    }
    r->state = S_IDLE;
    return 0;
}

/* ---- little-endian field access ---- */

static void put8(uint8_t *p, int o, uint8_t v) { p[o] = v; }
static void put16(uint8_t *p, int o, uint16_t v) { p[o] = (uint8_t)v; p[o+1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, int o, uint32_t v) { for (int i = 0; i < 4; i++) p[o+i] = (uint8_t)(v >> (8*i)); }
static void put64(uint8_t *p, int o, uint64_t v) { for (int i = 0; i < 8; i++) p[o+i] = (uint8_t)(v >> (8*i)); }
static void putf(uint8_t *p, int o, float f) { uint32_t v; memcpy(&v, &f, 4); put32(p, o, v); }
static void putstr(uint8_t *p, int o, const char *s, int n) { int i = 0; for (; i < n && s[i]; i++) p[o+i] = (uint8_t)s[i]; for (; i < n; i++) p[o+i] = 0; }
static uint16_t get16(const uint8_t *p, int o) { return (uint16_t)(p[o] | (p[o+1] << 8)); }
static uint32_t get32(const uint8_t *p, int o) { return (uint32_t)p[o] | ((uint32_t)p[o+1] << 8) | ((uint32_t)p[o+2] << 16) | ((uint32_t)p[o+3] << 24); }
static float getf(const uint8_t *p, int o) { uint32_t v = get32(p, o); float f; memcpy(&f, &v, 4); return f; }
static void getstr(const uint8_t *p, int o, char *s, int n) { memcpy(s, p + o, (size_t)n); s[n] = 0; }

/* ---- encoders (offsets follow the wire order: by type size, then extensions) ---- */

int mav_enc_heartbeat(const mav_heartbeat *m, uint8_t *p)
{
    put32(p, 0, m->custom_mode); put8(p, 4, m->type); put8(p, 5, m->autopilot);
    put8(p, 6, m->base_mode); put8(p, 7, m->system_status); put8(p, 8, 3);
    return 9;
}

int mav_enc_sys_status(const mav_sys_status *m, uint8_t *p)
{
    memset(p, 0, 43);
    put32(p, 0, m->present); put32(p, 4, m->enabled); put32(p, 8, m->health);
    put16(p, 12, m->load); put16(p, 14, m->voltage_mv); put16(p, 16, (uint16_t)m->current_ca);
    put16(p, 18, m->drop_rate); put16(p, 20, m->errors_comm); put8(p, 30, (uint8_t)m->remaining);
    return 43;
}

int mav_enc_gps_raw(const mav_gps_raw *m, uint8_t *p)
{
    put64(p, 0, m->time_us); put32(p, 8, (uint32_t)m->lat); put32(p, 12, (uint32_t)m->lon);
    put32(p, 16, (uint32_t)m->alt_mm); put16(p, 20, m->eph); put16(p, 22, m->epv);
    put16(p, 24, m->vel_cms); put16(p, 26, m->cog_cdeg); put8(p, 28, m->fix_type); put8(p, 29, m->sats);
    put32(p, 30, (uint32_t)m->alt_ell_mm); put32(p, 34, m->h_acc_mm); put32(p, 38, m->v_acc_mm);
    put32(p, 42, m->vel_acc_mms); put32(p, 46, m->hdg_acc); put16(p, 50, m->yaw_cdeg);
    return 52;
}

int mav_enc_attitude(const mav_attitude *m, uint8_t *p)
{
    put32(p, 0, m->time_ms); putf(p, 4, m->roll); putf(p, 8, m->pitch); putf(p, 12, m->yaw);
    putf(p, 16, m->p); putf(p, 20, m->q); putf(p, 24, m->r);
    return 28;
}

int mav_enc_global_pos(const mav_global_pos *m, uint8_t *p)
{
    put32(p, 0, m->time_ms); put32(p, 4, (uint32_t)m->lat); put32(p, 8, (uint32_t)m->lon);
    put32(p, 12, (uint32_t)m->alt_mm); put32(p, 16, (uint32_t)m->rel_alt_mm);
    put16(p, 20, (uint16_t)m->vx); put16(p, 22, (uint16_t)m->vy); put16(p, 24, (uint16_t)m->vz);
    put16(p, 26, m->hdg_cdeg);
    return 28;
}

int mav_enc_vfr_hud(const mav_vfr_hud *m, uint8_t *p)
{
    putf(p, 0, m->airspeed); putf(p, 4, m->groundspeed); putf(p, 8, m->alt); putf(p, 12, m->climb);
    put16(p, 16, (uint16_t)m->heading); put16(p, 18, m->throttle);
    return 20;
}

int mav_enc_command_ack(const mav_command_ack *m, uint8_t *p)
{
    put16(p, 0, m->command); put8(p, 2, m->result); put8(p, 3, m->progress);
    put32(p, 4, (uint32_t)m->param2); put8(p, 8, m->tsys); put8(p, 9, m->tcomp);
    return 10;
}

int mav_enc_statustext(const mav_statustext *m, uint8_t *p)
{
    memset(p, 0, 54);
    put8(p, 0, m->severity); putstr(p, 1, m->text, 50);
    return 54;
}

int mav_enc_param_value(const mav_param_value *m, uint8_t *p)
{
    putf(p, 0, m->value); put16(p, 4, m->count); put16(p, 6, m->index);
    putstr(p, 8, m->id, 16); put8(p, 24, m->type);
    return 25;
}

int mav_enc_mission_count(const mav_mission_count *m, uint8_t *p)
{
    put16(p, 0, m->count); put8(p, 2, m->tsys); put8(p, 3, m->tcomp); put8(p, 4, m->mission_type);
    return 5;
}

int mav_enc_mission_request_int(const mav_mission_request *m, uint8_t *p)
{
    put16(p, 0, m->seq); put8(p, 2, m->tsys); put8(p, 3, m->tcomp); put8(p, 4, m->mission_type);
    return 5;
}

int mav_enc_mission_item(const mav_mission_item *m, uint8_t *p)
{
    putf(p, 0, m->p1); putf(p, 4, m->p2); putf(p, 8, m->p3); putf(p, 12, m->p4);
    put32(p, 16, (uint32_t)m->x); put32(p, 20, (uint32_t)m->y); putf(p, 24, m->z);
    put16(p, 28, m->seq); put16(p, 30, m->command); put8(p, 32, m->tsys); put8(p, 33, m->tcomp);
    put8(p, 34, m->frame); put8(p, 35, m->current); put8(p, 36, m->autocontinue); put8(p, 37, m->mission_type);
    return 38;
}

int mav_enc_mission_ack(const mav_mission_ack *m, uint8_t *p)
{
    put8(p, 0, m->tsys); put8(p, 1, m->tcomp); put8(p, 2, m->type); put8(p, 3, m->mission_type);
    return 4;
}

int mav_enc_mission_current(const mav_mission_current *m, uint8_t *p)
{
    put16(p, 0, m->seq); put16(p, 2, m->total); put8(p, 4, m->state); put8(p, 5, m->mode);
    return 6;
}

int mav_enc_distance(const mav_distance *m, uint8_t *p)
{
    memset(p, 0, 39);
    put32(p, 0, m->time_ms); put16(p, 4, m->min_cm); put16(p, 6, m->max_cm); put16(p, 8, m->cur_cm);
    put8(p, 10, m->type); put8(p, 11, m->id); put8(p, 12, m->orientation); put8(p, 13, m->covariance);
    put8(p, 38, m->quality);
    return 39;
}

int mav_enc_home(const mav_home *m, uint8_t *p)
{
    memset(p, 0, 60);
    put32(p, 0, (uint32_t)m->lat); put32(p, 4, (uint32_t)m->lon); put32(p, 8, (uint32_t)m->alt_mm);
    putf(p, 12, m->x); putf(p, 16, m->y); putf(p, 20, m->z);
    putf(p, 24, 1.0f);                                         /* q = identity */
    return 60;
}

int mav_enc_ext_state(const mav_ext_state *m, uint8_t *p)
{
    put8(p, 0, m->vtol_state); put8(p, 1, m->landed_state);
    return 2;
}

/* ---- decoders ---- */

void mav_dec_heartbeat(const uint8_t *p, mav_heartbeat *m)
{
    m->custom_mode = get32(p, 0); m->type = p[4]; m->autopilot = p[5]; m->base_mode = p[6]; m->system_status = p[7];
}

void mav_dec_command_long(const uint8_t *p, mav_command_long *m)
{
    for (int i = 0; i < 7; i++) m->p[i] = getf(p, 4*i);
    m->command = get16(p, 28); m->tsys = p[30]; m->tcomp = p[31]; m->confirmation = p[32];
}

void mav_dec_command_int(const uint8_t *p, mav_command_int *m)
{
    for (int i = 0; i < 4; i++) m->p[i] = getf(p, 4*i);
    m->x = (int32_t)get32(p, 16); m->y = (int32_t)get32(p, 20); m->z = getf(p, 24);
    m->command = get16(p, 28); m->tsys = p[30]; m->tcomp = p[31]; m->frame = p[32];
}

void mav_dec_set_mode(const uint8_t *p, mav_set_mode *m)
{
    m->custom_mode = get32(p, 0); m->tsys = p[4]; m->base_mode = p[5];
}

void mav_dec_param_request_read(const uint8_t *p, mav_param_request_read *m)
{
    m->index = (int16_t)get16(p, 0); m->tsys = p[2]; m->tcomp = p[3]; getstr(p, 4, m->id, 16);
}

void mav_dec_param_set(const uint8_t *p, mav_param_set *m)
{
    m->value = getf(p, 0); m->tsys = p[4]; m->tcomp = p[5]; getstr(p, 6, m->id, 16); m->type = p[22];
}

void mav_dec_mission_count(const uint8_t *p, mav_mission_count *m)
{
    m->count = get16(p, 0); m->tsys = p[2]; m->tcomp = p[3]; m->mission_type = p[4];
}

void mav_dec_mission_request(const uint8_t *p, mav_mission_request *m)
{
    m->seq = get16(p, 0); m->tsys = p[2]; m->tcomp = p[3]; m->mission_type = p[4];
}

void mav_dec_mission_item(const uint8_t *p, mav_mission_item *m)
{
    m->p1 = getf(p, 0); m->p2 = getf(p, 4); m->p3 = getf(p, 8); m->p4 = getf(p, 12);
    m->x = (int32_t)get32(p, 16); m->y = (int32_t)get32(p, 20); m->z = getf(p, 24);
    m->seq = get16(p, 28); m->command = get16(p, 30); m->tsys = p[32]; m->tcomp = p[33];
    m->frame = p[34]; m->current = p[35]; m->autocontinue = p[36]; m->mission_type = p[37];
}

void mav_dec_mission_ack(const uint8_t *p, mav_mission_ack *m)
{
    m->tsys = p[0]; m->tcomp = p[1]; m->type = p[2]; m->mission_type = p[3];
}

void mav_dec_mission_list(const uint8_t *p, uint8_t *tsys, uint8_t *tcomp, uint8_t *mission_type)
{
    *tsys = p[0]; *tcomp = p[1]; *mission_type = p[2];
}
