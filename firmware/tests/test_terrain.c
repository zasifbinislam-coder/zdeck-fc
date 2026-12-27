/* Terrain following with a downward radar: slope + rolling ground, a paddy bund, a gap in the crop,
 * a false echo, radar failure mid-field, and the same field flown without terrain following. */
#include "harness.h"

#define AGL      2.5f     /* target height above the crop */
#define CROP_H   0.8f
#define BUND_N0  54.0f    /* bund (raised field border) 0.5 m high, 2 m wide, across every lane */
#define BUND_N1  56.0f
#define GAP_N0   40.0f    /* 3 m stretch with no crop: the radar sees the ground 0.8 m lower */
#define GAP_N1   43.0f

/* flat at home, then a 6 % slope with 0.8 m rolls (16 % steepest), and a bund */
static float terrain(float n, float e)
{
    if (n < 15.0f) return 0.0f;
    float x = n - 15.0f;
    float g = 0.06f*x + 0.4f*(1.0f - cosf(x/4.0f)) + 0.02f*e;
    if (n >= BUND_N0 && n <= BUND_N1) g += 0.5f;
    return g;
}

static int gap_on = 1;
static float crop(float n, float e)
{
    if (n < 18.0f || n > 92.0f || e < -3.0f || e > 15.0f) return 0.0f;
    if (gap_on && n >= GAP_N0 && n <= GAP_N1) return 0.0f;
    if (n >= BUND_N0 && n <= BUND_N1) return 0.0f;     /* nothing grows on the bund */
    return CROP_H;
}

typedef struct {
    float err_max, err_sum; int n;        /* height above the crop vs AGL, on spray legs */
    float gap_err;                        /* most negative error (dip) over the crop gap */
    float bund_climb;                     /* most extra height near the bund */
    float clear_min;                      /* closest the aircraft came to crop/ground in flight */
} stats;

static void observe(world *w, stats *st)
{
    float n = w->s.pos.x, e = w->s.pos.y;
    float h_crop = -w->s.pos.z - terrain(n, e) - CROP_H;       /* as if the crop were everywhere */
    if (w->v.armed && !w->v.landed && w->t > 3.0f) {
        float c = canopy_dist(w);
        if (n > 15.0f && c < st->clear_min) st->clear_min = c;
    }
    if (!w->v.spray_on) return;
    float err = h_crop - AGL;
    if (n >= GAP_N0 - 1.0f && n <= GAP_N1 + 2.0f) {
        if (-err > st->gap_err) st->gap_err = -err;
    } else if (n >= BUND_N0 - 1.0f && n <= BUND_N1 + 8.0f) {
        if (err > st->bund_climb) st->bund_climb = err;      /* deliberate: held up after the bund */
    } else {
        if (fabsf(err) > st->err_max) st->err_max = fabsf(err);
        st->err_sum += fabsf(err); st->n++;
    }
}

static void setup(world *w, int follow)
{
    world_init(w, 2.5f);
    w->sp.terrain = terrain; w->crop = crop; w->radar_on = 1;
    w->v.terrain_follow = follow;
    w->v.spray.rate_lpha = 20.0f; w->v.spray.swath = 4.0f;
    /* 3 lanes, 70 m, over the hill. Altitudes are above the crop when following terrain,
     * otherwise above home: then the same 2.5 m plus the crop height. */
    float alt = follow ? AGL : AGL + CROP_H;
    int lanes = fc_survey_ab(&w->v.mission, 20, 0, 90, 0, 12.0f, 4.0f, +1, alt, 5.0f, 3.0f);
    CHECK(lanes == 3);
}

static int fly(world *w, stats *st, float secs)
{
    for (int k = (int)(secs / DT); k > 0 && w->v.armed; k--) {
        tick(w); observe(w, st);
        if (w->v.mode == FC_MODE_AUTO && st->clear_min < 0.05f) return 0;   /* hit the crop/ground */
    }
    return 1;
}

static void scenarios(int quiet)
{
    static world w;

    /* ---- 1. terrain following over the whole field ---- */
    stats st = {0, 0, 0, 0, 0, 1e9f};
    setup(&w, 1); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_AUTO);
    int ok = fly(&w, &st, 300.0f);
    float top = 0;
    for (float n = 20; n <= 90; n += 0.5f) if (terrain(n, 0) > top) top = terrain(n, 0);
    unsigned acc = w.v.terrain.accepted, held = w.v.terrain.held, jumps = w.v.terrain.jumps;
    CHECK(ok && !w.v.armed && w.v.mission.done && !(w.v.failsafe & FC_FS_RADAR));
    CHECK(home_dist(&w) < 1.0f && w.s.touchdown < 0.8f);

    /* the crop gap sits on a steepening slope, so compare against the same field without it,
     * and against flying the gap without the hold (radar trusted at once) */
    stats sn = {0, 0, 0, 0, 0, 1e9f}, sh = {0, 0, 0, 0, 0, 1e9f};
    gap_on = 0; setup(&w, 1); takeoff(&w); w.in.mode = FC_MODE_AUTO; run(&w, 0.1f); fly(&w, &sn, 300.0f);
    gap_on = 1; setup(&w, 1); w.v.terrain.jump_dn_t = 0.0f;
    takeoff(&w); w.in.mode = FC_MODE_AUTO; run(&w, 0.1f); fly(&w, &sh, 300.0f);
    if (!quiet) {
        printf("1 follow    : ground rises %.1f m over the lanes; height above crop error max %.2f m, mean %.3f m\n",
               top, st.err_max, st.err_sum / (float)(st.n ? st.n : 1));
        printf("              crop gap: dips %.2f m (%.2f m without the gap, %.2f m without the hold)\n",
               st.gap_err, sn.gap_err, sh.gap_err);
        printf("              bund: up to %.2f m higher for a moment; closest to crop %.2f m\n",
               st.bund_climb, st.clear_min);
        printf("              radar: %u readings accepted, %u held (gap), %u steps taken\n", acc, held, jumps);
    }
    CHECK(st.err_max < 0.5f && st.err_sum / (float)(st.n ? st.n : 1) < 0.15f);
    CHECK(st.gap_err < sn.gap_err + 0.15f);   /* the gap itself adds little */
    CHECK(sh.gap_err > st.gap_err + 0.2f);    /* and the hold is what prevents the dip */
    CHECK(st.bund_climb < 0.9f);
    CHECK(st.clear_min > 1.5f);

    /* ---- 2. same field at a fixed height (no terrain following) ---- */
    stats sf = {0, 0, 0, 0, 0, 1e9f};
    setup(&w, 0); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    ok = fly(&w, &sf, 300.0f);
    if (!quiet)
        printf("2 fixed alt : %s at n=%.1f m, closest to crop %.2f m\n",
               ok ? "survived" : "flew into the crop/hill", w.s.pos.x, sf.clear_min);
    CHECK(!ok || sf.clear_min < 0.5f);        /* this is what terrain following is for */

    /* ---- 3. one false echo (bird, wire): no jump ---- */
    setup(&w, 1); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    for (int k = 0; k < 40000 && !w.v.spray_on; k++) tick(&w);
    run(&w, 1.0f);
    float before = -w.s.pos.z - terrain(w.s.pos.x, w.s.pos.y), peak = 0;
    w.radar_fake = 0.6f;                      /* "the crop is 0.6 m below" */
    for (int k = 0; k < 400; k++) {
        tick(&w);
        float h = -w.s.pos.z - terrain(w.s.pos.x, w.s.pos.y) - before;
        if (h > peak) peak = h;
    }
    if (!quiet) printf("3 false echo: height change %.2f m\n", peak);
    CHECK(peak < 0.25f);

    /* ---- 4. radar fails mid-lane -> RTL with break point; Auto refused while it is out ---- */
    stats s4 = {0, 0, 0, 0, 0, 1e9f};
    setup(&w, 1); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    for (int k = 0; k < 80000 && w.v.mission.idx < 3; k++) { tick(&w); observe(&w, &s4); }
    run(&w, 4.0f);
    w.radar_on = 0;
    float t_fail = w.t;
    for (int k = 0; k < 2000 && w.v.mode == FC_MODE_AUTO; k++) { tick(&w); observe(&w, &s4); }
    float react = w.t - t_fail;
    CHECK(w.v.mode == FC_MODE_RTL && (w.v.failsafe & FC_FS_RADAR) && w.v.mission.resume_valid);
    ok = fly(&w, &s4, 120.0f);
    CHECK(ok && !w.v.armed && home_dist(&w) < 1.0f);
    CHECK(s4.clear_min > 1.5f);
    w.in.arm = 0; run(&w, 0.5f);
    takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.2f);
    CHECK(w.v.mode == FC_MODE_LOITER);        /* radar still out: no Auto */
    w.radar_on = 1; run(&w, 0.5f);
    w.in.mode = FC_MODE_LOITER; run(&w, 0.2f);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.2f);
    CHECK(w.v.mode == FC_MODE_AUTO && w.v.mission.to_resume);
    ok = fly(&w, &s4, 300.0f);
    if (!quiet)
        printf("4 radar lost: RTL after %.2f s, closest to crop %.2f m; resumed after repair and finished\n",
               react, s4.clear_min);
    CHECK(ok && w.v.mission.done);
}

int main(void)
{
    static const unsigned seeds[] = {2024u, 3u, 77u};
    const int n = (int)(sizeof seeds / sizeof seeds[0]);
    for (int k = 0; k < n; k++) {
        int before = fails;
        seed = seeds[k];
        scenarios(k > 0);
        if (fails != before) printf("  ^ failed with noise seed %u\n", seeds[k]);
    }
    printf("all scenarios repeated with %d noise seeds\n", n);
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
