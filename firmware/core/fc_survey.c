#include "fc_survey.h"
#include <math.h>
#include <string.h>

#define MAX_IVL      512   /* lane pieces over the whole field */
#define MAX_PER_LINE 24
#define MAX_CELLS    64
#define MAX_BENDS    16

typedef struct { int lane; float s0, s1; int cell; } ivl;
typedef struct { int lane1, last, used; } cell;

/* planning scratch (static: no big stack frames; planning is not reentrant) */
static ivl  iv[MAX_IVL];
static cell cells[MAX_CELLS];
static int  members[MAX_IVL];

void fc_survey_defaults(fc_survey_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->swath = 4.0f; c->heading_deg = -1.0f;
    c->edge_margin = 0.5f; c->strict_edge = 0;
    c->obst_margin = 1.0f; c->clearance = 1.0f;
    c->alt = 2.5f; c->speed = 5.0f; c->transit_speed = 3.0f;
}

static float dot(fc_pt a, fc_pt b) { return a.n*b.n + a.e*b.e; }

/* where the line {p : p.w = o} enters and leaves polygon p, as along-lane coordinates s */
static int line_ivls(const fc_poly *p, fc_pt u, fc_pt w, float o, float (*out)[2], int max)
{
    float s[MAX_PER_LINE * 2]; int n = 0;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) {
        float oa = dot(p->v[j], w), ob = dot(p->v[i], w);
        if (((oa <= o && o < ob) || (ob <= o && o < oa)) && n < MAX_PER_LINE * 2) {
            float sa = dot(p->v[j], u), sb = dot(p->v[i], u);
            s[n++] = sa + (o - oa) / (ob - oa) * (sb - sa);
        }
    }
    for (int i = 1; i < n; i++) {
        float x = s[i]; int k = i - 1;
        while (k >= 0 && s[k] > x) { s[k+1] = s[k]; k--; }
        s[k+1] = x;
    }
    int m = 0;
    for (int i = 0; i + 1 < n && m < max; i += 2) { out[m][0] = s[i]; out[m][1] = s[i+1]; m++; }
    return m;
}

static int ivl_sub(float (*a)[2], int na, float lo, float hi, float (*out)[2], int max)
{
    int m = 0;
    for (int i = 0; i < na; i++) {
        if (hi <= a[i][0] || lo >= a[i][1]) { if (m < max) { out[m][0] = a[i][0]; out[m][1] = a[i][1]; m++; } continue; }
        if (lo > a[i][0] && m < max) { out[m][0] = a[i][0]; out[m][1] = lo; m++; }
        if (hi < a[i][1] && m < max) { out[m][0] = hi; out[m][1] = a[i][1]; m++; }
    }
    return m;
}

/* along-lane extent of the part of polygon p inside the band o0 <= o <= o1 */
static int band_extent(const fc_poly *p, fc_pt u, fc_pt w, float o0, float o1, float *smin, float *smax)
{
    int any = 0; float lo = 1e30f, hi = -1e30f;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) {
        float oa = dot(p->v[j], w), ob = dot(p->v[i], w), sa = dot(p->v[j], u), sb = dot(p->v[i], u);
        if (oa >= o0 && oa <= o1) { lo = fminf(lo, sa); hi = fmaxf(hi, sa); any = 1; }
        float edge[2] = {o0, o1};
        for (int k = 0; k < 2; k++) {
            float o = edge[k];
            if ((oa < o && o < ob) || (ob < o && o < oa)) {
                float s = sa + (o - oa) / (ob - oa) * (sb - sa);
                lo = fminf(lo, s); hi = fmaxf(hi, s); any = 1;
            }
        }
    }
    *smin = lo; *smax = hi;
    return any;
}

/* along-lane extent of the part of segment a-b inside the band o0 <= o <= o1 */
static int edge_in_band(fc_pt a, fc_pt b, fc_pt u, fc_pt w, float o0, float o1, float *lo, float *hi)
{
    float oa = dot(a, w), ob = dot(b, w), sa = dot(a, u), sb = dot(b, u);
    float t0 = 0.0f, t1 = 1.0f;
    if (fabsf(ob - oa) < 1e-9f) {
        if (oa < o0 || oa > o1) return 0;
    } else {
        float ta = (o0 - oa) / (ob - oa), tb = (o1 - oa) / (ob - oa);
        if (ta > tb) { float x = ta; ta = tb; tb = x; }
        t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
        if (t0 > t1) return 0;
    }
    float s0 = sa + t0*(sb - sa), s1 = sa + t1*(sb - sa);
    *lo = fminf(s0, s1); *hi = fmaxf(s0, s1);
    return 1;
}

static fc_pt at(fc_pt u, fc_pt w, float s, float o)
{
    fc_pt p = {s*u.n + o*w.n, s*u.e + o*w.e};
    return p;
}

static float dist(fc_pt a, fc_pt b) { float n = a.n - b.n, e = a.e - b.e; return sqrtf(n*n + e*e); }

/* fly from *cur to p through free space (spray off); falls back to `loose` if cur is outside it */
static int transit(fc_mission *m, const fc_region *r, const fc_region *loose, fc_pt *cur, fc_pt p,
                   const fc_survey_cfg *c, fc_survey_info *info)
{
    fc_pt bend[MAX_BENDS];
    int k = fc_region_path(r, *cur, p, c->clearance, bend, MAX_BENDS);
    if (k < 0) k = fc_region_path(loose, *cur, p, c->clearance, bend, MAX_BENDS);
    if (k < 0) return -3;
    for (int i = 0; i < k; i++) {
        if (!fc_mission_add(m, bend[i].n, bend[i].e, c->alt, c->transit_speed, 0)) return -2;
        info->transit_m += dist(*cur, bend[i]);
        *cur = bend[i];
    }
    return 0;
}

int fc_survey_poly(fc_mission *m, const fc_poly *field, const fc_poly *obst, int n_obst,
                   const fc_survey_cfg *c, float start_n, float start_e, fc_survey_info *info_out)
{
    fc_survey_info info;
    memset(&info, 0, sizeof info);
    if (!fc_poly_valid(field) || c->swath <= 0.0f || c->speed <= 0.0f || c->transit_speed <= 0.0f) return -1;
    for (int k = 0; k < n_obst; k++) if (!fc_poly_valid(&obst[k])) return -1;

    /* lane direction */
    float hdg = c->heading_deg;
    if (hdg < 0.0f) {
        float best = -1;
        for (int i = 0, j = field->n - 1; i < field->n; j = i++) {
            float l = dist(field->v[i], field->v[j]);
            if (l > best) { best = l; hdg = atan2f(field->v[i].e - field->v[j].e, field->v[i].n - field->v[j].n) * 57.2957795f; }
        }
        if (hdg < 0.0f) hdg += 180.0f;
    }
    info.heading_deg = hdg;
    const float h = hdg * 0.01745329252f;
    const fc_pt u = {cosf(h), sinf(h)}, w = {-sinf(h), cosf(h)};

    /* lane offsets: the outer swaths end flush with the field's sides, the ones between are evenly
     * spaced at most one swath apart (a little overlap rather than spray over the neighbour) */
    float omin = 1e30f, omax = -1e30f;
    for (int i = 0; i < field->n; i++) { float o = dot(field->v[i], w); omin = fminf(omin, o); omax = fmaxf(omax, o); }
    const float hs = 0.5f*c->swath, width = omax - omin;
    int lanes = width > c->swath ? (int)ceilf((width - c->swath) / c->swath - 1e-3f) + 1 : 1;
    const float spacing = lanes > 1 ? (width - c->swath) / (float)(lanes - 1) : 0.0f;
    const float o_first = lanes > 1 ? omin + hs : 0.5f*(omin + omax);

    /* ---- pieces of every lane, grouped into cells ---- */
    int n_iv = 0, n_cells = 0;
    for (int k = 0; k < lanes; k++) {
        float o = o_first + (float)k * spacing;
        float A[MAX_PER_LINE][2], B[MAX_PER_LINE][2];
        int na = line_ivls(field, u, w, o, A, MAX_PER_LINE);
        if (c->strict_edge) {
            /* wherever a field edge passes through the swath band, part of the swath is outside:
             * cut that stretch out of the lane */
            for (int i = 0, j = field->n - 1; i < field->n; j = i++) {
                float lo, hi;
                if (!edge_in_band(field->v[j], field->v[i], u, w, o - hs + 1e-3f, o + hs - 1e-3f, &lo, &hi)) continue;
                na = ivl_sub(A, na, lo, hi, B, MAX_PER_LINE);
                memcpy(A, B, sizeof(float) * 2 * (size_t)na);
            }
        }
        for (int i = 0; i < na; i++) { A[i][0] += c->edge_margin; A[i][1] -= c->edge_margin; }
        for (int q = 0; q < n_obst; q++) {
            float lo, hi;
            if (!band_extent(&obst[q], u, w, o - hs - c->obst_margin, o + hs + c->obst_margin, &lo, &hi)) continue;
            na = ivl_sub(A, na, lo - c->obst_margin, hi + c->obst_margin, B, MAX_PER_LINE);
            memcpy(A, B, sizeof(float) * 2 * (size_t)na);
        }

        int first_here = n_iv;
        for (int i = 0; i < na; i++) {
            if (A[i][1] - A[i][0] < 0.5f) continue;
            if (n_iv >= MAX_IVL) return -2;
            iv[n_iv].lane = k; iv[n_iv].s0 = A[i][0]; iv[n_iv].s1 = A[i][1]; iv[n_iv].cell = -1;
            n_iv++;
        }
        /* a piece continues a cell when it is the only piece overlapping that cell's previous
         * lane, and that cell overlaps only this piece; anything else (split, merge) starts cells */
        for (int i = first_here; i < n_iv; i++) {
            int hit = -1, hits = 0;
            for (int cc = 0; cc < n_cells; cc++) {
                if (cells[cc].lane1 != k - 1) continue;
                ivl *p = &iv[cells[cc].last];
                if (fminf(p->s1, iv[i].s1) > fmaxf(p->s0, iv[i].s0)) { hit = cc; hits++; }
            }
            int ok = hits == 1;
            if (ok) {
                ivl *p = &iv[cells[hit].last];
                for (int j = first_here; j < n_iv; j++)
                    if (j != i && fminf(p->s1, iv[j].s1) > fmaxf(p->s0, iv[j].s0)) ok = 0;
            }
            if (ok) {
                iv[i].cell = hit;
            } else {
                if (n_cells >= MAX_CELLS) return -2;
                iv[i].cell = n_cells;
                cells[n_cells].used = 0;
                n_cells++;
            }
        }
        for (int i = first_here; i < n_iv; i++) { cells[iv[i].cell].lane1 = k; cells[iv[i].cell].last = i; }
    }

    /* ---- fly the cells, nearest entry first ---- */
    const fc_region free_r = {field, obst, n_obst}, loose = {0, obst, n_obst};
    fc_pt cur = {start_n, start_e};
    for (int done = 0; done < n_cells; done++) {
        int best = -1, best_rev = 0, best_flip = 0; float bd = 1e30f;
        for (int cc = 0; cc < n_cells; cc++) {
            if (cells[cc].used) continue;
            int nm = 0;
            for (int i = 0; i < n_iv; i++) if (iv[i].cell == cc) members[nm++] = i;
            for (int rev = 0; rev < 2; rev++)
                for (int flip = 0; flip < 2; flip++) {
                    ivl *e = &iv[members[rev ? nm - 1 : 0]];
                    float o = o_first + (float)e->lane * spacing;
                    float d = dist(cur, at(u, w, flip ? e->s1 : e->s0, o));
                    if (d < bd) { bd = d; best = cc; best_rev = rev; best_flip = flip; }
                }
        }
        cells[best].used = 1;
        int nm = 0;
        for (int i = 0; i < n_iv; i++) if (iv[i].cell == best) members[nm++] = i;
        int flip = best_flip;
        for (int q = 0; q < nm; q++, flip = !flip) {
            ivl *e = &iv[members[best_rev ? nm - 1 - q : q]];
            float o = o_first + (float)e->lane * spacing;
            fc_pt s = at(u, w, flip ? e->s1 : e->s0, o), t = at(u, w, flip ? e->s0 : e->s1, o);
            int r = transit(m, &free_r, &loose, &cur, s, c, &info);
            if (r < 0) return r;
            if (!fc_mission_add(m, t.n, t.e, c->alt, c->speed, 1)) return -2;
            info.spray_m += dist(s, t);
            info.lanes++;
            cur = t;
        }
        info.cells++;
    }
    if (info_out) *info_out = info;
    return info.lanes;
}
