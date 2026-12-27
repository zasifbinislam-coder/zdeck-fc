#include "fc_poly.h"
#include <math.h>
#include <string.h>

#define EPS 1e-6f

static float cross3(fc_pt a, fc_pt b, fc_pt c) { return (b.n - a.n)*(c.e - a.e) - (b.e - a.e)*(c.n - a.n); }

int fc_poly_add(fc_poly *p, float n, float e)
{
    if (p->n >= FC_POLY_MAX) return 0;
    p->v[p->n].n = n; p->v[p->n].e = e; p->n++;
    return 1;
}

float fc_poly_area(const fc_poly *p)
{
    float a = 0;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) a += p->v[j].n * p->v[i].e - p->v[i].n * p->v[j].e;
    return 0.5f * a;
}

/* proper crossing of segments ab and cd (touching does not count) */
static int seg_cross(fc_pt a, fc_pt b, fc_pt c, fc_pt d)
{
    float d1 = cross3(a, b, c), d2 = cross3(a, b, d), d3 = cross3(c, d, a), d4 = cross3(c, d, b);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

int fc_poly_valid(const fc_poly *p)
{
    if (p->n < 3 || fabsf(fc_poly_area(p)) < 0.01f) return 0;
    for (int i = 0; i < p->n; i++)
        for (int j = i + 2; j < p->n; j++) {
            if (i == 0 && j == p->n - 1) continue;              /* neighbours share a corner */
            if (seg_cross(p->v[i], p->v[(i+1) % p->n], p->v[j], p->v[(j+1) % p->n])) return 0;
        }
    return 1;
}

int fc_poly_inside(const fc_poly *p, fc_pt q)
{
    int c = 0;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) {
        fc_pt a = p->v[j], b = p->v[i];
        if ((a.e > q.e) != (b.e > q.e)) {
            float n = a.n + (q.e - a.e) / (b.e - a.e) * (b.n - a.n);
            if (q.n < n) c = !c;
        }
    }
    return c;
}

static float seg_dist(fc_pt q, fc_pt a, fc_pt b)
{
    float dn = b.n - a.n, de = b.e - a.e, l2 = dn*dn + de*de;
    float t = l2 > EPS ? ((q.n - a.n)*dn + (q.e - a.e)*de) / l2 : 0.0f;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    float x = a.n + t*dn - q.n, y = a.e + t*de - q.e;
    return sqrtf(x*x + y*y);
}

float fc_poly_sdist(const fc_poly *p, fc_pt q)
{
    float d = 1e30f;
    for (int i = 0, j = p->n - 1; i < p->n; j = i++) {
        float s = seg_dist(q, p->v[j], p->v[i]);
        if (s < d) d = s;
    }
    return fc_poly_inside(p, q) ? d : -d;
}

int fc_region_inside(const fc_region *r, fc_pt q)
{
    if (r->incl && !fc_poly_inside(r->incl, q)) return 0;
    for (int k = 0; k < r->n_excl; k++) if (fc_poly_inside(&r->excl[k], q)) return 0;
    return 1;
}

float fc_region_sdist(const fc_region *r, fc_pt q)
{
    float d = r->incl ? fc_poly_sdist(r->incl, q) : 1e30f;
    for (int k = 0; k < r->n_excl; k++) {
        float x = -fc_poly_sdist(&r->excl[k], q);
        if (x < d) d = x;
    }
    return d;
}

/* free, allowing points on (within 1 mm of) a boundary */
static int free_loose(const fc_region *r, fc_pt q)
{
    return fc_region_inside(r, q) || fabsf(fc_region_sdist(r, q)) < 1e-3f;
}

/* parameters t in [0,1] where segment a-b meets the edges of p */
static int seg_hits(const fc_poly *p, fc_pt a, fc_pt b, float *t, int n, int max)
{
    fc_pt ab = {b.n - a.n, b.e - a.e};
    float l2 = ab.n*ab.n + ab.e*ab.e;
    for (int i = 0, j = p->n - 1; i < p->n && n < max - 2; j = i++) {
        fc_pt c = p->v[j], d = p->v[i], cd = {d.n - c.n, d.e - c.e}, ca = {c.n - a.n, c.e - a.e};
        float den = ab.n*cd.e - ab.e*cd.n;
        if (fabsf(den) < EPS * (1.0f + l2)) {                     /* parallel */
            if (fabsf(ca.n*ab.e - ca.e*ab.n) > 1e-3f * sqrtf(l2) || l2 < EPS) continue;
            float tc = (ca.n*ab.n + ca.e*ab.e) / l2;              /* collinear: overlap ends */
            float td = ((d.n - a.n)*ab.n + (d.e - a.e)*ab.e) / l2;
            if (tc > 0 && tc < 1) t[n++] = tc;
            if (td > 0 && td < 1) t[n++] = td;
            continue;
        }
        float tt = (ca.n*cd.e - ca.e*cd.n) / den, u = (ca.n*ab.e - ca.e*ab.n) / den;
        if (tt > 0 && tt < 1 && u >= -1e-5f && u <= 1 + 1e-5f) t[n++] = tt;
    }
    return n;
}

int fc_region_seg_ok(const fc_region *r, fc_pt a, fc_pt b)
{
    if (!free_loose(r, a) || !free_loose(r, b)) return 0;
    float t[96]; int n = 0;
    t[n++] = 0.0f;
    if (r->incl) n = seg_hits(r->incl, a, b, t, n, 95);
    for (int k = 0; k < r->n_excl; k++) n = seg_hits(&r->excl[k], a, b, t, n, 95);
    t[n++] = 1.0f;
    for (int i = 1; i < n; i++) {                                 /* insertion sort, n is small */
        float x = t[i]; int j = i - 1;
        while (j >= 0 && t[j] > x) { t[j+1] = t[j]; j--; }
        t[j+1] = x;
    }
    /* between two boundary contacts the segment is entirely in or entirely out: test the middle */
    for (int i = 1; i < n; i++) {
        if (t[i] - t[i-1] < 1e-6f) continue;
        float m = 0.5f*(t[i] + t[i-1]);
        fc_pt q = {a.n + m*(b.n - a.n), a.e + m*(b.e - a.e)};
        if (!free_loose(r, q)) return 0;
    }
    return 1;
}

/* ---- shortest path: visibility graph over corners that stick into the free space ---- */

#define MAX_NODES 128
static fc_pt nodes[MAX_NODES];
static float dist[MAX_NODES];
static int   prev[MAX_NODES], done[MAX_NODES];

static int add_corners(const fc_poly *p, int want_reflex, float clr, const fc_region *r, int n)
{
    float s = fc_poly_area(p) > 0 ? 1.0f : -1.0f;
    for (int i = 0; i < p->n && n < MAX_NODES; i++) {
        fc_pt a = p->v[(i + p->n - 1) % p->n], v = p->v[i], b = p->v[(i + 1) % p->n];
        int reflex = cross3(a, v, b) * s < 0;
        if (reflex != want_reflex) continue;
        float d1n = a.n - v.n, d1e = a.e - v.e, d2n = b.n - v.n, d2e = b.e - v.e;
        float l1 = sqrtf(d1n*d1n + d1e*d1e), l2 = sqrtf(d2n*d2n + d2e*d2e);
        if (l1 < EPS || l2 < EPS) continue;
        d1n /= l1; d1e /= l1; d2n /= l2; d2e /= l2;
        float bn = d1n + d2n, be = d1e + d2e, bl = sqrtf(bn*bn + be*be);
        if (bl < 1e-3f) continue;                                 /* straight: not a corner */
        /* the bisector points into the narrow side of the corner, which is where the polygon is
         * NOT for a reflex corner of the inclusion and a convex corner of an exclusion: go the
         * other way, far enough to keep `clr` from both edges */
        float half = 0.5f * acosf(fmaxf(-1.0f, fminf(1.0f, d1n*d2n + d1e*d2e)));
        float off = clr / fmaxf(0.3f, sinf(half));
        fc_pt q = {v.n - bn/bl*off, v.e - be/bl*off};
        if (fc_region_inside(r, q)) nodes[n++] = q;
    }
    return n;
}

int fc_region_path(const fc_region *r, fc_pt a, fc_pt b, float clearance, fc_pt *out, int max)
{
    if (max < 1 || !free_loose(r, a) || !free_loose(r, b)) return -1;
    if (fc_region_seg_ok(r, a, b)) { out[0] = b; return 1; }

    int n = 0;
    nodes[n++] = a; nodes[n++] = b;
    if (r->incl) n = add_corners(r->incl, 1, clearance, r, n);
    for (int k = 0; k < r->n_excl; k++) n = add_corners(&r->excl[k], 0, clearance, r, n);

    for (int i = 0; i < n; i++) { dist[i] = 1e30f; prev[i] = -1; done[i] = 0; }
    dist[0] = 0;
    for (;;) {                                                    /* Dijkstra, O(n^2) */
        int u = -1;
        for (int i = 0; i < n; i++) if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0 || dist[u] >= 1e30f) return -1;
        if (u == 1) break;
        done[u] = 1;
        for (int v = 0; v < n; v++) {
            if (done[v]) continue;
            float dn = nodes[v].n - nodes[u].n, de = nodes[v].e - nodes[u].e;
            float d = dist[u] + sqrtf(dn*dn + de*de);
            if (d < dist[v] && fc_region_seg_ok(r, nodes[u], nodes[v])) { dist[v] = d; prev[v] = u; }
        }
    }
    int len = 0;
    for (int v = 1; v != 0; v = prev[v]) len++;
    if (len > max) return -1;
    for (int v = 1, k = len - 1; v != 0; v = prev[v], k--) out[k] = nodes[v];
    return len;
}
