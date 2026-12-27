/* Spray mission: A-B field, track accuracy, dose accuracy, and tank-empty break-point resume. */
#include "harness.h"

/* field: A-B lane 40 m long running north, 5 lanes of 4 m to the east = 800 m^2 */
#define AN 10.0f
#define AE 0.0f
#define BN 50.0f
#define BE 0.0f
#define FIELD_W 20.0f
#define SWATH 4.0f
#define RATE 20.0f
#define AREA_HA (5 * SWATH * 40.0f / 10000.0f)

typedef struct {
    float xt_max, on_l, off_l, xt_sum; int xt_n;
    int   was_spraying, dry_seen;
    float dry_n, dry_e;          /* true position where the liquid actually stopped */
    float first_n, first_e;      /* true position where spraying started again */
    int   first_seen;
} stats;

static void observe(world *w, stats *st)
{
    float used = w->flow_lpm * DT / 60.0f;
    if (w->v.spray_on) st->on_l += used; else st->off_l += used;

    if (w->v.spray_on) {
        const fc_mission *m = &w->v.mission;
        fc_wp b = m->wp[m->idx];
        float dn = b.n - m->an, de = b.e - m->ae, len = sqrtf(dn*dn + de*de);
        if (len > 1.0f && !m->to_resume) {
            float rn = w->s.pos.x - m->an, re = w->s.pos.y - m->ae;
            float xt = fabsf(-rn*de/len + re*dn/len);
            if (xt > st->xt_max) st->xt_max = xt;
            st->xt_sum += xt; st->xt_n++;
        }
        if (!st->first_seen) { st->first_seen = 1; st->first_n = w->s.pos.x; st->first_e = w->s.pos.y; }
    }
    if (!st->dry_seen && w->tank_l <= 0.0f) {
        st->dry_seen = 1; st->dry_n = w->s.pos.x; st->dry_e = w->s.pos.y;
    }
}

/* run until disarmed; returns 1 if it disarmed before the timeout */
static int fly_until_disarm(world *w, stats *st, float timeout)
{
    for (int n = (int)(timeout / DT); n > 0 && w->v.armed; n--) { tick(w); observe(w, st); }
    return !w->v.armed;
}

static void plan(world *w)
{
    int lanes = fc_survey_ab(&w->v.mission, AN, AE, BN, BE, FIELD_W, SWATH, +1, 3.0f, 4.0f, 3.0f);
    CHECK(lanes == 5 && w->v.mission.count == 10);
    w->v.spray.rate_lpha = RATE; w->v.spray.swath = SWATH;
}

static void scenarios(int quiet)
{
    static world w;
    stats st = {0};

    /* ---- refusals ---- */
    world_init(&w, 2.5f);
    w.in.mode = FC_MODE_AUTO; w.in.arm = 1; run(&w, 0.2f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_MODE));        /* no arming straight into Auto */
    world_init(&w, 2.5f); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.2f);
    CHECK(w.v.mode == FC_MODE_LOITER && w.v.mode_refused == 1);  /* empty mission */

    /* ---- 1. full field on one tank ---- */
    world_init(&w, 2.5f); plan(&w); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_AUTO);
    float t0 = w.t;
    int ok = fly_until_disarm(&w, &st, 400.0f);
    float dose = w.sprayed_l / AREA_HA;
    if (!quiet) {
        printf("1 full field: %d lanes in %.0f s, cross-track max %.2f m mean %.3f m, dose %.1f L/ha (target %.0f)\n",
               5, w.t - t0, st.xt_max, st.xt_sum / (float)(st.xt_n ? st.xt_n : 1), dose, RATE);
        printf("              off-lane liquid %.3f L of %.2f L, tank estimate %.2f L (true %.2f L), landed %.2f m from home\n",
               st.off_l, w.sprayed_l, w.v.spray.tank_l, w.tank_l, home_dist(&w));
    }
    CHECK(ok && w.v.mission.done && !(w.v.failsafe & FC_FS_TANK));
    CHECK(st.xt_max < 0.3f);
    CHECK(fabsf(dose - RATE) < 0.1f * RATE);
    CHECK(st.off_l < 0.02f * w.sprayed_l);
    CHECK(fabsf(w.v.spray.tank_l - w.tank_l) < 0.1f);
    CHECK(home_dist(&w) < 1.0f && w.s.touchdown < 0.8f);

    /* ---- 2. tank runs dry mid-field -> RTL -> refill -> resume at the break point ---- */
    stats s1 = {0}, s2 = {0};
    world_init(&w, 1.0f); plan(&w); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    ok = fly_until_disarm(&w, &s1, 400.0f);
    float first_l = w.sprayed_l;
    CHECK(ok && (w.v.failsafe & FC_FS_TANK) && !w.v.mission.done && w.v.mission.resume_valid);
    CHECK(home_dist(&w) < 1.0f);
    float bn = w.v.mission.r_n, be = w.v.mission.r_e;
    float stop_err = sqrtf((bn - s1.dry_n)*(bn - s1.dry_n) + (be - s1.dry_e)*(be - s1.dry_e));
    int resume_lane = w.v.mission.resume_idx / 2 + 1;

    /* refill; Auto stays refused until the spray system is refilled */
    w.in.arm = 0; w.in.mode = FC_MODE_LOITER; run(&w, 0.5f);
    w.tank_l = 2.0f; w.sp.mass = w.dry_mass + w.tank_l;
    fc_spray_refill(&w.v.spray, 2.0f);
    takeoff(&w);
    CHECK(!(w.v.failsafe & FC_FS_TANK));
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_AUTO && w.v.mission.to_resume);
    ok = fly_until_disarm(&w, &s2, 400.0f);
    float gap = sqrtf((s2.first_n - bn)*(s2.first_n - bn) + (s2.first_e - be)*(s2.first_e - be));
    float dose2 = w.sprayed_l / AREA_HA;
    if (!quiet) {
        printf("2 tank dry  : ran dry on lane %d after %.2f L; break point %.2f m from where the liquid stopped\n",
               resume_lane, first_l, stop_err);
        printf("              resumed spraying %.2f m from the break point, finished, dose %.1f L/ha over both flights\n",
               gap, dose2);
    }
    CHECK(stop_err < 1.0f);
    CHECK(gap < 0.5f);
    CHECK(ok && w.v.mission.done);
    CHECK(fabsf(dose2 - RATE) < 0.1f * RATE);
    CHECK(s1.xt_max < 0.3f && s2.xt_max < 0.3f);

    /* ---- 3. RC loss during the mission -> RTL with break point; pilot resumes in the air ---- */
    stats s3 = {0};
    world_init(&w, 2.5f); plan(&w); takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
    for (int n = 0; n < 40000 && w.v.mission.idx < 4; n++) { tick(&w); observe(&w, &s3); }
    run(&w, 3.0f);                                   /* part-way down lane 2 */
    w.in.rc_ok = 0; run(&w, 1.0f);
    CHECK(w.v.mode == FC_MODE_RTL && w.v.mission.resume_valid);
    run(&w, 5.0f);
    w.in.rc_ok = 1; run(&w, 0.5f);
    w.in.mode = FC_MODE_LOITER; run(&w, 0.5f);       /* pilot flicks the switch back to Auto */
    w.in.mode = FC_MODE_AUTO; run(&w, 0.5f);
    CHECK(w.v.mode == FC_MODE_AUTO && w.v.mission.to_resume);
    ok = fly_until_disarm(&w, &s3, 400.0f);
    if (!quiet) printf("3 RC loss   : RTL, resumed from break point in the air, finished, dose %.1f L/ha\n",
                       w.sprayed_l / AREA_HA);
    CHECK(ok && w.v.mission.done);
    CHECK(fabsf(w.sprayed_l / AREA_HA - RATE) < 0.1f * RATE);
}

int main(void)
{
    static const unsigned seeds[] = {2024u, 1u, 7u, 99u, 12345u};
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
