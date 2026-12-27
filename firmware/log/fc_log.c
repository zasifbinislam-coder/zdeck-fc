#include "fc_log.h"
#include <stdarg.h>
#include <string.h>

#define HEAD1 0xA3
#define HEAD2 0x95
#define R2D   57.2957795f
/* writer and drain run in different threads of one core: keep the compiler from moving the
 * head/tail update across the copy */
#define BARRIER() __asm__ volatile("" ::: "memory")

typedef struct { uint8_t type; const char *name, *fmt, *cols; } log_def;

/* every record starts with TimeUS (Q) except FMT itself */
static const log_def defs[] = {
    {LOG_PARM, "PARM", "QNf",            "TimeUS,Name,Value"},
    {LOG_MSG,  "MSG",  "QZ",             "TimeUS,Message"},
    {LOG_MODE, "MODE", "QBI",            "TimeUS,Mode,Failsafe"},
    {LOG_XINI, "XINI", "Qfffffffffffff", "TimeUS,Q1,Q2,Q3,Q4,VN,VE,VD,PN,PE,PD,GBX,GBY,GBZ"},
    {LOG_XPRD, "XPRD", "Qfffffff",       "TimeUS,GX,GY,GZ,AX,AY,AZ,DT"},
    {LOG_XBAR, "XBAR", "Qff",            "TimeUS,Alt,SD"},
    {LOG_XYAW, "XYAW", "Qff",            "TimeUS,Yaw,SD"},
    {LOG_XGPS, "XGPS", "Qffffffff",      "TimeUS,VN,VE,VD,PN,PE,VSD,PSD,Delay"},
    {LOG_XCLP, "XCLP", "Qf",             "TimeUS,Ratio"},
    {LOG_ATT,  "ATT",  "Qffffff",        "TimeUS,Roll,Pitch,Yaw,GyrX,GyrY,GyrZ"},
    {LOG_POS,  "POS",  "Qffffff",        "TimeUS,PN,PE,PD,VN,VE,VD"},
    {LOG_CTUN, "CTUN", "Qffffff",        "TimeUS,AltSP,Alt,Climb,ClimbFF,Thr,Hover"},
    {LOG_NTUN, "NTUN", "QffHB",          "TimeUS,PSN,PSE,WP,Done"},
    {LOG_RCIN, "RCIN", "QffffBBB",       "TimeUS,Roll,Pitch,Yaw,Thr,Arm,Mode,Ok"},
    {LOG_RCOU, "RCOU", "Qffffffff",      "TimeUS,M1,M2,M3,M4,M5,M6,M7,M8"},
    {LOG_SPRY, "SPRY", "QBffff",         "TimeUS,On,Pump,Flow,Target,Tank"},
    {LOG_TERR, "TERR", "QfffB",          "TimeUS,Ground,Rate,AGL,Ok"},
    {LOG_FNCE, "FNCE", "QfI",            "TimeUS,Room,Breach"},
};

static int fsize(char c)
{
    switch (c) {
    case 'b': case 'B': case 'M': return 1;
    case 'h': case 'H': case 'c': case 'C': return 2;
    case 'i': case 'I': case 'f': case 'n': case 'e': case 'E': case 'L': return 4;
    case 'd': case 'q': case 'Q': return 8;
    case 'N': return 16;
    case 'Z': return 64;
    }
    return 0;
}

static int fmt_size(const char *f) { int n = 0; while (*f) n += fsize(*f++); return n; }

static const log_def *find(uint8_t type)
{
    for (unsigned i = 0; i < sizeof defs / sizeof defs[0]; i++) if (defs[i].type == type) return &defs[i];
    return 0;
}

/* ---- ring ---- */

void fc_log_init(fc_log *l) { memset(l, 0, sizeof *l); l->last_mode = -1; }

uint32_t fc_log_pending(const fc_log *l) { return l->head - l->tail; }

static int put(fc_log *l, const uint8_t *rec, int n)
{
    if ((uint32_t)n > FC_LOG_RING - (l->head - l->tail)) { l->dropped++; return 0; }
    for (int i = 0; i < n; i++) l->ring[(l->head + (uint32_t)i) % FC_LOG_RING] = rec[i];
    BARRIER();
    l->head += (uint32_t)n;
    l->written++;
    return 1;
}

int fc_log_read(fc_log *l, uint8_t *out, int max)
{
    int n = 0;
    uint32_t head = l->head;
    BARRIER();
    while (n < max && l->tail != head) { out[n++] = l->ring[l->tail % FC_LOG_RING]; l->tail++; }
    BARRIER();
    return n;
}

/* ---- writing ---- */

static void put_str(uint8_t *p, const char *s, int n)
{
    int i = 0;
    for (; s && s[i] && i < n; i++) p[i] = (uint8_t)s[i];
    for (; i < n; i++) p[i] = 0;
}

static void write_fmt(fc_log *l, uint8_t type, const char *name, const char *fmt, const char *cols)
{
    uint8_t r[89];
    r[0] = HEAD1; r[1] = HEAD2; r[2] = LOG_FMT;
    r[3] = type; r[4] = (uint8_t)(type == LOG_FMT ? 89 : 3 + fmt_size(fmt));
    put_str(r + 5, name, 4); put_str(r + 9, fmt, 16); put_str(r + 25, cols, 64);
    put(l, r, 89);
}

static int vrec(fc_log *l, uint8_t type, uint64_t t, va_list ap)
{
    const log_def *d = find(type);
    if (!d) return 0;
    uint8_t r[3 + 255], *p = r + 3;
    r[0] = HEAD1; r[1] = HEAD2; r[2] = type;
    for (int i = 0; i < 8; i++) *p++ = (uint8_t)(t >> (8*i));
    for (const char *f = d->fmt + 1; *f; f++) {
        switch (*f) {
        case 'f': { float x = (float)va_arg(ap, double); memcpy(p, &x, 4); p += 4; break; }
        case 'B': case 'b': case 'M': *p++ = (uint8_t)va_arg(ap, int); break;
        case 'H': case 'h': { unsigned x = (unsigned)va_arg(ap, int); p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); p += 2; break; }
        case 'I': case 'i': { unsigned x = va_arg(ap, unsigned); for (int i = 0; i < 4; i++) *p++ = (uint8_t)(x >> (8*i)); break; }
        case 'N': put_str(p, va_arg(ap, const char *), 16); p += 16; break;
        case 'Z': put_str(p, va_arg(ap, const char *), 64); p += 64; break;
        default: return 0;                                   /* not used by our records */
        }
    }
    return put(l, r, (int)(p - r));
}

int fc_log_rec(fc_log *l, uint8_t type, uint64_t t, ...)
{
    va_list ap; va_start(ap, t);
    int r = vrec(l, type, t, ap);
    va_end(ap);
    return r;
}

void fc_log_start(fc_log *l, const char *const *names, const float *values, int n)
{
    write_fmt(l, LOG_FMT, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns");
    for (unsigned i = 0; i < sizeof defs / sizeof defs[0]; i++)
        write_fmt(l, defs[i].type, defs[i].name, defs[i].fmt, defs[i].cols);
    for (int i = 0; i < n; i++) fc_log_rec(l, LOG_PARM, 0, names[i], (double)values[i]);
    l->started = 1;
}

void fc_log_text(fc_log *l, uint64_t t, const char *s) { fc_log_rec(l, LOG_MSG, t, s); }

void fc_log_ekf_init(fc_log *l, uint64_t t, fc_quat q, fc_vec3 v, fc_vec3 p, fc_vec3 b)
{
    fc_log_rec(l, LOG_XINI, t, (double)q.w, (double)q.x, (double)q.y, (double)q.z, (double)v.x, (double)v.y, (double)v.z,
               (double)p.x, (double)p.y, (double)p.z, (double)b.x, (double)b.y, (double)b.z);
}
void fc_log_ekf_predict(fc_log *l, uint64_t t, fc_vec3 g, fc_vec3 a, float dt)
{
    fc_log_rec(l, LOG_XPRD, t, (double)g.x, (double)g.y, (double)g.z, (double)a.x, (double)a.y, (double)a.z, (double)dt);
}
void fc_log_ekf_baro(fc_log *l, uint64_t t, float alt, float sd) { fc_log_rec(l, LOG_XBAR, t, (double)alt, (double)sd); }
void fc_log_ekf_yaw(fc_log *l, uint64_t t, float yaw, float sd) { fc_log_rec(l, LOG_XYAW, t, (double)yaw, (double)sd); }
void fc_log_ekf_gnss(fc_log *l, uint64_t t, fc_vec3 v, float n, float e, float vsd, float psd, float delay)
{
    fc_log_rec(l, LOG_XGPS, t, (double)v.x, (double)v.y, (double)v.z, (double)n, (double)e, (double)vsd, (double)psd, (double)delay);
}
void fc_log_ekf_clip(fc_log *l, uint64_t t, float r) { fc_log_rec(l, LOG_XCLP, t, (double)r); }

void fc_log_vehicle(fc_log *l, uint64_t t, const fc_vehicle *v, const fc_inputs *in, const float *m, unsigned div)
{
    if ((int)v->mode != l->last_mode || v->failsafe != l->last_fs) {
        fc_log_rec(l, LOG_MODE, t, (int)v->mode, v->failsafe);
        l->last_mode = (int)v->mode; l->last_fs = v->failsafe;
    }
    if (div > 1 && (l->div++ % div) != 0) return;
    float r, p, y;
    fc_quat_to_euler(in->q, &r, &p, &y);
    fc_log_rec(l, LOG_ATT, t, (double)(r*R2D), (double)(p*R2D), (double)(y*R2D),
               (double)(in->gyro.x*R2D), (double)(in->gyro.y*R2D), (double)(in->gyro.z*R2D));
    fc_log_rec(l, LOG_POS, t, (double)in->pos.x, (double)in->pos.y, (double)in->pos.z,
               (double)in->vel.x, (double)in->vel.y, (double)in->vel.z);
    fc_log_rec(l, LOG_CTUN, t, (double)v->alt_sp, (double)-in->pos.z, (double)-in->vel.z, (double)v->climb_ff,
               (double)v->thrust, (double)(v->alt.hover + v->alt.vel.integ));
    fc_log_rec(l, LOG_NTUN, t, (double)v->pos_sp.x, (double)v->pos_sp.y, v->mission.idx, v->mission.done);
    fc_log_rec(l, LOG_RCIN, t, (double)in->roll, (double)in->pitch, (double)in->yaw, (double)in->throttle,
               in->arm, (int)in->mode, in->rc_ok);
    fc_log_rec(l, LOG_RCOU, t, (double)m[0], (double)m[1], (double)m[2], (double)m[3],
               (double)m[4], (double)m[5], (double)m[6], (double)m[7]);
    fc_log_rec(l, LOG_SPRY, t, v->spray_on, (double)v->pump, (double)in->flow_lpm,
               (double)v->spray.target_lpm, (double)v->spray.tank_l);
    if (v->terrain.valid)
        fc_log_rec(l, LOG_TERR, t, (double)v->terrain.ground, (double)v->terrain.rate, (double)v->terrain.agl,
                   fc_terrain_ok(&v->terrain));
    if (v->fence.enable)
        fc_log_rec(l, LOG_FNCE, t, (double)fc_fence_room(&v->fence, v->home, in->pos.x, in->pos.y),
                   fc_fence_breach(&v->fence, v->home, in->pos.x, in->pos.y, -in->pos.z));
}

/* ---- reading ---- */

void fc_log_reader_init(fc_log_reader *r, const uint8_t *buf, uint32_t len)
{
    memset(r, 0, sizeof *r);
    r->buf = buf; r->len = len;
}

int fc_log_next(fc_log_reader *r)
{
    while (r->pos + 3 <= r->len) {
        const uint8_t *h = r->buf + r->pos;
        if (h[0] != HEAD1 || h[1] != HEAD2) { r->pos++; continue; }       /* resync */
        uint8_t type = h[2];
        if (type == LOG_FMT) {
            if (r->pos + 89 > r->len) return 0;
            uint8_t t = h[3];
            r->fmt_len[t] = h[4];
            memcpy(r->name[t], h + 5, 4); r->name[t][4] = 0;
            memcpy(r->fmt[t], h + 9, 16); r->fmt[t][16] = 0;
            r->pos += 89;
            continue;
        }
        if (!r->fmt_len[type] || r->pos + r->fmt_len[type] > r->len) { r->pos++; continue; }
        r->type = type; r->payload = h + 3;
        r->pos += r->fmt_len[type];
        return 1;
    }
    return 0;
}

double fc_log_field(const fc_log_reader *r, int idx)
{
    const char *f = r->fmt[r->type];
    const uint8_t *p = r->payload;
    for (int i = 0; i < idx && f[i]; i++) p += fsize(f[i]);
    switch (f[idx]) {
    case 'f': { float x; memcpy(&x, p, 4); return x; }
    case 'B': case 'M': return p[0];
    case 'b': return (int8_t)p[0];
    case 'H': return (uint16_t)(p[0] | (p[1] << 8));
    case 'h': return (int16_t)(p[0] | (p[1] << 8));
    case 'I': { uint32_t x; memcpy(&x, p, 4); return x; }
    case 'i': { int32_t x; memcpy(&x, p, 4); return x; }
    case 'Q': { uint64_t x = 0; for (int i = 7; i >= 0; i--) x = (x << 8) | p[i]; return (double)x; }
    case 'd': { double x; memcpy(&x, p, 8); return x; }
    }
    return 0;
}
