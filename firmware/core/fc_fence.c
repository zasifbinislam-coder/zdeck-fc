#include "fc_fence.h"
#include <math.h>
#include <string.h>

void fc_fence_init(fc_fence *f)
{
    memset(f, 0, sizeof *f);
    f->max_alt = 30.0f; f->radius = 300.0f; f->margin = 2.0f;
}

static int has_poly(const fc_fence *f) { return (f->enable & FC_FENCE_POLY) && (f->incl.n >= 3 || f->n_excl > 0); }

static fc_region region(const fc_fence *f)
{
    fc_region r = {f->incl.n >= 3 ? &f->incl : 0, f->excl, f->n_excl};
    return r;
}

float fc_fence_room(const fc_fence *f, fc_vec3 home, float n, float e)
{
    float room = 1e30f;
    if (has_poly(f)) {
        fc_region r = region(f);
        fc_pt p = {n, e};
        room = fc_region_sdist(&r, p);
    }
    if (f->enable & FC_FENCE_RADIUS) {
        float dn = n - home.x, de = e - home.y, x = f->radius - sqrtf(dn*dn + de*de);
        if (x < room) room = x;
    }
    return room;
}

unsigned fc_fence_breach(const fc_fence *f, fc_vec3 home, float n, float e, float alt)
{
    unsigned b = 0;
    if (has_poly(f)) {
        fc_region r = region(f);
        fc_pt p = {n, e};
        if (!fc_region_inside(&r, p)) b |= FC_FENCE_POLY;
    }
    if ((f->enable & FC_FENCE_RADIUS)) {
        float dn = n - home.x, de = e - home.y;
        if (dn*dn + de*de > f->radius*f->radius) b |= FC_FENCE_RADIUS;
    }
    if ((f->enable & FC_FENCE_ALT) && alt > -home.z + f->max_alt) b |= FC_FENCE_ALT;
    return b;
}

static int leg_ok(const fc_fence *f, fc_vec3 home, fc_pt a, fc_pt b)
{
    if (has_poly(f)) {
        fc_region r = region(f);
        if (!fc_region_seg_ok(&r, a, b)) return 0;
    }
    /* the circle is convex: both ends inside is enough */
    if (fc_fence_breach(f, home, a.n, a.e, -home.z) & FC_FENCE_RADIUS) return 0;
    if (fc_fence_breach(f, home, b.n, b.e, -home.z) & FC_FENCE_RADIUS) return 0;
    return 1;
}

int fc_fence_line_ok(const fc_fence *f, fc_vec3 home, float n0, float e0, float n1, float e1)
{
    fc_pt a = {n0, e0}, b = {n1, e1};
    return !f->enable || (leg_ok(f, home, a, b) && fc_fence_room(f, home, n1, e1) >= f->margin);
}

int fc_fence_mission_ok(const fc_fence *f, fc_vec3 home, const fc_mission *m, float n, float e)
{
    if (!f->enable) return 1;
    fc_pt p = {n, e};
    int first = 0;
    if (m->resume_valid) {
        fc_pt r = {m->r_n, m->r_e};
        if (!leg_ok(f, home, p, r)) return 0;
        p = r; first = m->resume_idx;
    }
    for (int i = first; i < m->count; i++) {
        fc_pt q = {m->wp[i].n, m->wp[i].e};
        if (!leg_ok(f, home, p, q)) return 0;
        if ((f->enable & FC_FENCE_ALT) && m->wp[i].alt > f->max_alt) return 0;
        p = q;
    }
    /* legs before the break point were flown already, but must still have been legal */
    for (int i = 1; i < first; i++) {
        fc_pt a = {m->wp[i-1].n, m->wp[i-1].e}, q = {m->wp[i].n, m->wp[i].e};
        if (!leg_ok(f, home, a, q)) return 0;
    }
    return 1;
}

/* nearest point on polygon p's boundary to q */
static fc_pt nearest_on(const fc_poly *p, fc_pt q)
{
    fc_pt best = q; float bd = 1e30f;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) {
        fc_pt a = p->v[j], b = p->v[i];
        float dn = b.n - a.n, de = b.e - a.e, l2 = dn*dn + de*de;
        float t = l2 > 1e-9f ? ((q.n - a.n)*dn + (q.e - a.e)*de) / l2 : 0.0f;
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
        fc_pt c = {a.n + t*dn, a.e + t*de};
        float d = (c.n - q.n)*(c.n - q.n) + (c.e - q.e)*(c.e - q.e);
        if (d < bd) { bd = d; best = c; }
    }
    return best;
}

int fc_fence_route(const fc_fence *f, fc_pt a, fc_pt b, fc_pt *out, int max)
{
    if (!has_poly(f) || max < 2) return -1;
    fc_region r = region(f);
    int k = 0;
    /* outside the allowed area, or inside a no-fly one: first out, 1.5 m past the nearest edge */
    for (int i = -1; i < r.n_excl; i++) {
        const fc_poly *p = i < 0 ? r.incl : &r.excl[i];
        if (!p) continue;
        const fc_region one = {i < 0 ? p : 0, i < 0 ? 0 : p, i < 0 ? 0 : 1};
        if (fc_region_inside(&one, a)) continue;
        fc_pt c = nearest_on(p, a);
        float dn = c.n - a.n, de = c.e - a.e, d = sqrtf(dn*dn + de*de);
        if (d < 1e-3f || k >= max) return -1;
        fc_pt in = {c.n + dn/d*1.5f, c.e + de/d*1.5f};
        if (!fc_region_inside(&r, in)) return -1;
        out[k++] = in; a = in;
    }
    int n = fc_region_path(&r, a, b, 1.5f, out + k, max - k);
    return n < 0 ? -1 : k + n;
}
