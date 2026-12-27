/* Polygon fields: geometry, lane planning over convex / concave / obstacle fields, and one
 * L-shaped field with a pond flown in the closed loop. */
#include "harness.h"
#include "../core/fc_survey.h"

static fc_poly mkpoly(const float *xy, int n)
{
    fc_poly p; p.n = 0;
    for (int i = 0; i < n; i++) fc_poly_add(&p, xy[2*i], xy[2*i+1]);
    return p;
}

static fc_poly rect(float n0, float e0, float n1, float e1)
{
    float xy[] = {n0, e0, n1, e0, n1, e1, n0, e1};
    return mkpoly(xy, 4);
}

static fc_poly rotate(fc_poly p, float deg, float cn, float ce)
{
    float a = deg * D2R, c = cosf(a), s = sinf(a);
    for (int i = 0; i < p.n; i++) {
        float n = p.v[i].n - cn, e = p.v[i].e - ce;
        p.v[i].n = cn + c*n - s*e; p.v[i].e = ce + s*n + c*e;
    }
    return p;
}

static void geometry(void)
{
    /* L: 40 x 40 with the north-east 20 x 20 quarter missing */
    float L[] = {0,0, 40,0, 40,20, 20,20, 20,40, 0,40};
    fc_poly l = mkpoly(L, 6);
    fc_pt in = {10, 30}, out = {30, 30}, a = {35, 10}, b = {10, 35};
    CHECK(fc_poly_valid(&l) && fabsf(fabsf(fc_poly_area(&l)) - 1200.0f) < 0.01f);
    CHECK(fc_poly_inside(&l, in) && !fc_poly_inside(&l, out));
    CHECK(fabsf(fc_poly_sdist(&l, in) - 10.0f) < 1e-3f && fabsf(fc_poly_sdist(&l, out) + 10.0f) < 1e-3f);

    fc_region r = {&l, 0, 0};
    CHECK(!fc_region_seg_ok(&r, a, b));                       /* straight line cuts the notch */
    fc_pt e1 = {0, 0}, e2 = {40, 0};
    CHECK(fc_region_seg_ok(&r, e1, e2));                      /* along an edge is allowed */
    fc_pt path[8];
    int k = fc_region_path(&r, a, b, 1.0f, path, 8);
    CHECK(k == 2 && fc_region_seg_ok(&r, a, path[0]) && fc_region_seg_ok(&r, path[0], b));
    CHECK(k == 2 && path[0].n < 20.0f && path[0].e < 20.0f && path[0].n > 18.0f);   /* round the inner corner */

    /* a pond in the middle of a square: go around it */
    fc_poly sq = rect(0, 0, 40, 40), pond = rect(15, 15, 25, 25);
    fc_region rp = {&sq, &pond, 1};
    fc_pt c = {20, 5}, d = {20, 35}, mid = {20, 20};
    CHECK(!fc_region_inside(&rp, mid) && !fc_region_seg_ok(&rp, c, d));
    k = fc_region_path(&rp, c, d, 1.0f, path, 8);
    int clear = k > 0;
    fc_pt prev = c;
    for (int i = 0; i < k; i++) { clear &= fc_region_seg_ok(&rp, prev, path[i]); prev = path[i]; }
    CHECK(k == 3 && clear);
    CHECK(fc_region_path(&rp, c, mid, 1.0f, path, 8) == -1);  /* target inside the pond */

    float bow[] = {0,0, 10,10, 10,0, 0,10};                   /* self-crossing */
    fc_poly bt = mkpoly(bow, 4);
    CHECK(!fc_poly_valid(&bt));
}

typedef struct {
    float cover, over, eff; int legs_ok, lanes, cells, wps;
} plan_stats;

/* every leg stays in free space; how much of the field gets sprayed; how much spray leaves it */
static plan_stats check_plan(const fc_mission *m, const fc_poly *field, const fc_poly *obst, int n_obst,
                             float swath, fc_pt start)
{
    plan_stats ps = {0, 0, 0, 1, 0, 0, m->count};
    fc_region r = {field, obst, n_obst};
    fc_pt p = start;
    float spray = 0, all = 0;
    for (int i = 0; i < m->count; i++) {
        fc_pt q = {m->wp[i].n, m->wp[i].e};
        if (i > 0 && !fc_region_seg_ok(&r, p, q)) ps.legs_ok = 0;
        float l = sqrtf((q.n-p.n)*(q.n-p.n) + (q.e-p.e)*(q.e-p.e));
        all += l; if (m->wp[i].spray) spray += l;
        p = q;
    }
    ps.eff = spray / all;

    /* coverage of points at least 1 m inside the free space, 0.5 m grid */
    float lo_n = 1e9f, hi_n = -1e9f, lo_e = 1e9f, hi_e = -1e9f;
    for (int i = 0; i < field->n; i++) {
        lo_n = fminf(lo_n, field->v[i].n); hi_n = fmaxf(hi_n, field->v[i].n);
        lo_e = fminf(lo_e, field->v[i].e); hi_e = fmaxf(hi_e, field->v[i].e);
    }
    int pts = 0, hit = 0;
    const float hs = 0.5f*swath + 0.01f;
    for (float n = lo_n; n <= hi_n; n += 0.5f)
        for (float e = lo_e; e <= hi_e; e += 0.5f) {
            fc_pt q = {n, e};
            if (fc_region_sdist(&r, q) < 1.0f) continue;
            pts++;
            for (int i = 1; i < m->count; i++) {
                if (!m->wp[i].spray) continue;
                float an = m->wp[i-1].n, ae = m->wp[i-1].e, dn = m->wp[i].n - an, de = m->wp[i].e - ae;
                float len = sqrtf(dn*dn + de*de), s = ((n-an)*dn + (e-ae)*de) / len, x = (-(n-an)*de + (e-ae)*dn) / len;
                if (s >= 0 && s <= len && fabsf(x) <= hs) { hit++; break; }
            }
        }
    ps.cover = pts ? (float)hit / (float)pts : 0;

    /* spray band area that lands outside the field or on an obstacle */
    int bs = 0, bo = 0;
    for (int i = 1; i < m->count; i++) {
        if (!m->wp[i].spray) continue;
        float an = m->wp[i-1].n, ae = m->wp[i-1].e, dn = m->wp[i].n - an, de = m->wp[i].e - ae;
        float len = sqrtf(dn*dn + de*de), un = dn/len, ue = de/len;
        for (float s = 0; s <= len; s += 0.5f)
            for (float x = -0.5f*swath + 0.25f; x < 0.5f*swath; x += 0.5f) {
                fc_pt q = {an + s*un - x*ue, ae + s*ue + x*un};
                bs++;
                if (!fc_region_inside(&r, q)) bo++;
            }
    }
    ps.over = bs ? (float)bo / (float)bs : 0;
    return ps;
}

static void planner(void)
{
    fc_survey_cfg cfg; fc_survey_defaults(&cfg);
    static fc_mission m;
    fc_survey_info info;
    fc_pt home = {-5, -5};

    struct { const char *name; fc_poly field; fc_poly obst[2]; int n_obst; float min_cover, hdg; } cases[7];
    for (int i = 0; i < 7; i++) cases[i].hdg = -1.0f;
    int nc = 0;
    cases[nc].name = "rectangle 60x40, rotated 30 deg"; cases[nc].field = rotate(rect(0, 0, 60, 40), 30, 30, 20);
    cases[nc].n_obst = 0; cases[nc].min_cover = 0.97f; nc++;
    float L[] = {0,0, 60,0, 60,24, 24,24, 24,60, 0,60};
    cases[nc].name = "L-shape"; cases[nc].field = mkpoly(L, 6); cases[nc].n_obst = 0; cases[nc].min_cover = 0.97f; nc++;
    float U[] = {0,0, 50,0, 50,50, 34,50, 34,16, 16,16, 16,50, 0,50};
    cases[nc].name = "U-shape (two arms)"; cases[nc].field = mkpoly(U, 8); cases[nc].n_obst = 0; cases[nc].min_cover = 0.95f; nc++;
    cases[nc].name = "U-shape, lanes across the arms"; cases[nc].field = mkpoly(U, 8); cases[nc].n_obst = 0;
    cases[nc].min_cover = 0.95f; cases[nc].hdg = 0.0f; nc++;
    float T[] = {0,0, 70,10, 20,55};
    cases[nc].name = "triangle"; cases[nc].field = mkpoly(T, 3); cases[nc].n_obst = 0; cases[nc].min_cover = 0.93f; nc++;
    cases[nc].name = "square + pond + pole"; cases[nc].field = rect(0, 0, 60, 60);
    cases[nc].obst[0] = rect(20, 25, 32, 40); cases[nc].obst[1] = rect(45, 10, 45.6f, 10.6f);
    cases[nc].n_obst = 2; cases[nc].min_cover = 0.93f; nc++;
    float Z[] = {0,0, 15,-4, 30,3, 48,-2, 62,6, 58,30, 66,44, 40,52, 30,38, 20,50, 4,44, 8,22};
    cases[nc].name = "irregular 12 corners"; cases[nc].field = mkpoly(Z, 12); cases[nc].n_obst = 0; cases[nc].min_cover = 0.94f; nc++;

    printf("%-32s %5s %5s %4s %7s %7s %6s %s\n", "field", "lanes", "cells", "wps", "cover", "outside", "spray%", "legs");
    for (int i = 0; i < nc; i++) {
        for (int strict = 0; strict < 2; strict++) {
            fc_mission_init(&m);
            cfg.strict_edge = strict; cfg.heading_deg = cases[i].hdg;
            int r = fc_survey_poly(&m, &cases[i].field, cases[i].obst, cases[i].n_obst, &cfg, home.n, home.e, &info);
            CHECK(r > 0);
            if (r <= 0) { printf("%s: planner returned %d\n", cases[i].name, r); continue; }
            plan_stats ps = check_plan(&m, &cases[i].field, cases[i].obst, cases[i].n_obst, cfg.swath, home);
            printf("%-32s %5d %5d %4d %6.1f%% %6.2f%% %5.0f%% %s\n", strict ? "  ... strict edge" : cases[i].name,
                   info.lanes, info.cells, ps.wps, 100*ps.cover, 100*ps.over, 100*ps.eff, ps.legs_ok ? "inside" : "LEAVE");
            CHECK(ps.legs_ok);
            if (cases[i].hdg == 0.0f) CHECK(info.cells >= 3);     /* base + one cell per arm */
            CHECK(ps.cover >= cases[i].min_cover - (strict ? 0.04f : 0.0f));
            CHECK(ps.over < (strict ? 0.002f : 0.03f));
            if (cases[i].n_obst) {        /* no part of the swath lands on the pond or the pole */
                fc_region ob = {0, cases[i].obst, cases[i].n_obst};
                int onto = 0;
                for (int k = 1; k < m.count; k++) {
                    if (!m.wp[k].spray) continue;
                    float an = m.wp[k-1].n, ae = m.wp[k-1].e, dn = m.wp[k].n - an, de = m.wp[k].e - ae;
                    float len = sqrtf(dn*dn + de*de), un = dn/len, ue = de/len;
                    for (float s = 0; s <= len; s += 0.1f)
                        for (float x = -0.5f*cfg.swath; x <= 0.5f*cfg.swath; x += 0.25f) {
                            fc_pt q = {an + s*un - x*ue, ae + s*ue + x*un};
                            if (fc_region_sdist(&ob, q) < 0.5f) onto++;
                        }
                }
                CHECK(onto == 0);
            }
        }
    }

    /* refusals */
    cfg.heading_deg = -1.0f;
    fc_poly bad; bad.n = 0; fc_poly_add(&bad, 0, 0); fc_poly_add(&bad, 10, 0);
    fc_mission_init(&m);
    CHECK(fc_survey_poly(&m, &bad, 0, 0, &cfg, 0, 0, &info) == -1);
    fc_poly big = rect(0, 0, 1000, 1000);                     /* 250 lanes: too many waypoints */
    CHECK(fc_survey_poly(&m, &big, 0, 0, &cfg, 0, 0, &info) == -2);
}

/* ---- the L-shaped field with a pond, flown ---- */
static fc_poly fly_field, fly_pond;

static void flight(int quiet)
{
    static world w;
    world_init(&w, 2.5f);
    float L[] = {10,-10, 46,-10, 46,6, 26,6, 26,26, 10,26};
    fly_field = mkpoly(L, 6);
    fly_pond = rect(15, 10, 20, 16);
    fc_survey_cfg cfg; fc_survey_defaults(&cfg);
    cfg.alt = 3.0f; cfg.speed = 4.0f; cfg.transit_speed = 3.0f;
    fc_survey_info info;
    int r = fc_survey_poly(&w.v.mission, &fly_field, &fly_pond, 1, &cfg, 0, 0, &info);
    CHECK(r > 0);
    w.v.spray.rate_lpha = 20.0f; w.v.spray.swath = cfg.swath;
    takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_AUTO);

    fc_region rg = {&fly_field, &fly_pond, 1};
    float on_l = 0, bad_l = 0, xt_max = 0, t0 = w.t;
    for (int k = (int)(500.0f / DT); k > 0 && w.v.armed; k--) {
        tick(&w);
        float used = w.flow_lpm * DT / 60.0f;
        fc_pt p = {w.s.pos.x, w.s.pos.y};
        if (w.v.spray_on) {
            on_l += used;
            if (fc_region_sdist(&rg, p) < -0.5f) bad_l += used;   /* nozzle beyond the edge/pond */
            const fc_mission *m = &w.v.mission;
            fc_wp b = m->wp[m->idx];
            float dn = b.n - m->an, de = b.e - m->ae, len = sqrtf(dn*dn + de*de);
            if (len > 1.0f) {
                float xt = fabsf(-(p.n - m->an)*de/len + (p.e - m->ae)*dn/len);
                if (xt > xt_max) xt_max = xt;
            }
        }
    }
    float area = fabsf(fc_poly_area(&fly_field)) - fabsf(fc_poly_area(&fly_pond));
    float dose = w.sprayed_l / (area / 10000.0f);
    if (!quiet)
        printf("flight L+pond: %d lanes, %d cells, %.0f s; cross-track max %.2f m; dose %.1f L/ha over %.0f m^2 "
               "(edge margins leave a little unsprayed); outside/pond %.3f L; landed %.2f m from home\n",
               info.lanes, info.cells, w.t - t0, xt_max, dose, area, bad_l, home_dist(&w));
    CHECK(!w.v.armed && w.v.mission.done);
    CHECK(xt_max < 0.35f);
    CHECK(dose > 17.0f && dose < 21.0f);
    CHECK(bad_l < 0.01f * on_l);
    CHECK(home_dist(&w) < 1.0f);
}

int main(void)
{
    geometry();
    planner();
    static const unsigned seeds[] = {2024u, 5u};
    for (int k = 0; k < 2; k++) {
        int before = fails;
        seed = seeds[k];
        flight(k > 0);
        if (fails != before) printf("  ^ failed with noise seed %u\n", seeds[k]);
    }
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
