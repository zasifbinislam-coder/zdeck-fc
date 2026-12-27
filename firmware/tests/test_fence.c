/* Geofence: arming, the pilot stopped at the fence and the ceiling, a no-fly house, missions that
 * leave the fence, and breaches (AltHold drift, Stabilize climb) that bring it home around the house. */
#include "harness.h"

/* L-shaped allowed area: a north arm (e -14..10) and an east arm (n -10..10), home in the corner.
 * A house fills the north arm from e = -6 to its east edge at n 30..38: the way past is west of it. */
static void fence_setup(world *w)
{
    fc_fence *f = &w->v.fence;
    fc_fence_init(f);
    f->incl.n = 0;
    fc_poly_add(&f->incl, -10, -14); fc_poly_add(&f->incl, -10, 60); fc_poly_add(&f->incl, 10, 60);
    fc_poly_add(&f->incl, 10, 10);   fc_poly_add(&f->incl, 60, 10);  fc_poly_add(&f->incl, 60, -14);
    f->excl[0].n = 0;
    fc_poly_add(&f->excl[0], 30, -6); fc_poly_add(&f->excl[0], 38, -6);
    fc_poly_add(&f->excl[0], 38, 10); fc_poly_add(&f->excl[0], 30, 10);
    f->n_excl = 1;
    f->max_alt = 20.0f; f->margin = 2.0f;
    f->enable = FC_FENCE_POLY | FC_FENCE_ALT;
}

static float room(const world *w) { return fc_fence_room(&w->v.fence, w->v.home, w->s.pos.x, w->s.pos.y); }
static int in_house(const world *w)
{
    fc_pt p = {w->s.pos.x, w->s.pos.y};
    return fc_poly_inside(&w->v.fence.excl[0], p);
}

/* pilot in Loiter steering to (n, e) with the sticks (yaw stays north) */
static int steer(world *w, float n, float e, float secs)
{
    for (int k = (int)(secs / DT); k > 0; k--) {
        float dn = n - w->s.pos.x, de = e - w->s.pos.y;
        if (sqrtf(dn*dn + de*de) < 1.0f) { w->in.pitch = w->in.roll = 0; return 1; }
        w->in.pitch = fmaxf(-0.6f, fminf(0.6f, -0.2f*dn));
        w->in.roll  = fmaxf(-0.6f, fminf(0.6f,  0.2f*de));
        tick(w);
    }
    w->in.pitch = w->in.roll = 0;
    return 0;
}

static void scenarios(int quiet)
{
    static world w;

    /* ---- arming ---- */
    world_init(&w, 2.5f); fence_setup(&w);
    for (int i = 0; i < w.v.fence.incl.n; i++) w.v.fence.incl.v[i].e += 20.0f;   /* home 6 m outside */
    w.in.arm = 0; run(&w, 0.5f); w.in.arm = 1; run(&w, 0.5f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_FENCE));
    world_init(&w, 2.5f); fence_setup(&w);
    w.in.mode = FC_MODE_ALTHOLD; w.in.gnss_ok = 0; w.gnss_on = 0;
    w.in.arm = 0; run(&w, 0.5f); w.in.arm = 1; run(&w, 0.5f);
    CHECK(!w.v.armed && (w.v.prearm_fail & FC_PA_FENCE));          /* no position, no fence */

    /* ---- pilot pushes into the fence, diagonally along it, into the house, through the ceiling ---- */
    world_init(&w, 2.5f); fence_setup(&w); takeoff(&w);
    CHECK(w.v.armed);
    float rmin = 1e9f;
    w.in.roll = 1.0f;                                              /* full right: east, 30 s */
    for (int k = 0; k < (int)(30.0f/DT); k++) { tick(&w); rmin = fminf(rmin, room(&w)); }
    float east_stop = w.s.pos.y;
    w.in.roll = 1.0f; w.in.pitch = -1.0f;                          /* diagonal: slides north to the edge */
    for (int k = 0; k < (int)(15.0f/DT); k++) { tick(&w); rmin = fminf(rmin, room(&w)); }
    float slide_n = w.s.pos.x, slide_e = w.s.pos.y;
    w.in.roll = 0; w.in.pitch = 0; run(&w, 2.0f);
    steer(&w, 0, 0, 40.0f);
    w.in.pitch = -1.0f;                                            /* straight north at the house */
    float house_n = 0;
    for (int k = 0; k < (int)(25.0f/DT); k++) { tick(&w); rmin = fminf(rmin, room(&w)); house_n = fmaxf(house_n, w.s.pos.x); }
    w.in.pitch = 0; run(&w, 2.0f);
    w.in.throttle = 1.0f; float top = 0;                           /* full climb */
    for (int k = 0; k < (int)(20.0f/DT); k++) { tick(&w); top = fmaxf(top, -w.s.pos.z); }
    w.in.throttle = 0.5f; run(&w, 1.0f);
    if (!quiet) {
        printf("pilot east  : stopped at e = %.2f (fence 60, margin 2); diagonal slid to n = %.2f, e = %.2f\n",
               east_stop, slide_n, slide_e);
        printf("pilot north : stopped at n = %.2f in front of the house (wall at 30); ceiling: climbed to %.2f m (20, margin 2)\n",
               house_n, top);
        printf("              closest to any fence %.2f m, failsafe never needed: %s\n", rmin, w.v.failsafe ? "NO" : "yes");
    }
    CHECK(east_stop > 56.0f && east_stop < 59.0f);
    CHECK(slide_n > 6.5f && slide_n < 9.0f && slide_e > 56.0f);    /* slid north along the east edge */
    CHECK(house_n > 26.5f && house_n < 29.0f);
    CHECK(top > 17.0f && top < 19.0f);
    CHECK(rmin > 0.5f && !(w.v.failsafe & FC_FS_FENCE));

    /* ---- AltHold drift out at the far end -> RTL around the house ---- */
    world_init(&w, 2.5f); fence_setup(&w); takeoff(&w);
    int ok = steer(&w, 0, -10, 20) && steer(&w, 45, -10, 40) && steer(&w, 45, 5, 30);
    CHECK(ok);
    w.in.mode = FC_MODE_ALTHOLD; run(&w, 0.5f);
    w.in.roll = 0.5f;                                              /* pushes east, out of the arm */
    for (int k = 0; k < (int)(10.0f/DT) && !(w.v.failsafe & FC_FS_FENCE); k++) tick(&w);
    w.in.roll = 0.0f;
    CHECK(w.v.mode == FC_MODE_RTL && (w.v.failsafe & FC_FS_FENCE));
    float out_by = -room(&w);
    int back_in = 0, house = 0, route = w.v.rtl_route_n;
    float worst_after = 1e9f;
    for (int k = (int)(120.0f/DT); k > 0 && w.v.armed; k--) {
        tick(&w);
        float r = room(&w);
        if (r > 1.0f) back_in = 1;                                 /* properly back in */
        if (back_in) worst_after = fminf(worst_after, r);
        house |= in_house(&w);
    }
    if (!quiet)
        printf("AltHold out : breach %.1f m beyond the fence -> RTL on a %d-point route; after re-entry closest to "
               "fence %.2f m; over the house: %s; landed %.2f m from home\n",
               out_by, route, worst_after, house ? "YES" : "no", home_dist(&w));
    CHECK(route >= 3);                                            /* back in + two corners of the house */
    CHECK(!house && worst_after > 0.5f);
    CHECK(!w.v.armed && home_dist(&w) < 1.0f);

    /* ---- Stabilize climbs through the ceiling -> RTL below it ---- */
    world_init(&w, 2.5f); fence_setup(&w); takeoff(&w);
    w.in.mode = FC_MODE_STABILIZE; w.in.throttle = 0.75f; run(&w, 0.1f);
    CHECK(w.v.mode == FC_MODE_STABILIZE);
    float peak = 0;
    for (int k = (int)(60.0f/DT); k > 0 && w.v.mode == FC_MODE_STABILIZE; k--) { tick(&w); peak = fmaxf(peak, -w.s.pos.z); }
    CHECK(w.v.mode == FC_MODE_RTL && (w.v.failsafe & FC_FS_FENCE));
    w.in.throttle = 0.5f;
    for (int k = (int)(80.0f/DT); k > 0 && w.v.armed; k--) { tick(&w); peak = fmaxf(peak, -w.s.pos.z); }
    if (!quiet) printf("Stabilize up: ceiling breached -> RTL, highest %.1f m, landed %.2f m from home\n", peak, home_dist(&w));
    CHECK(peak < 24.0f && !w.v.armed && home_dist(&w) < 1.0f);

    /* ---- missions: one leaving the fence is refused, one inside flies ---- */
    world_init(&w, 2.5f); fence_setup(&w);
    fc_survey_ab(&w.v.mission, -6, 15, -6, 55, 24.0f, 4.0f, -1, 3.0f, 4.0f, 3.0f);   /* last lane n = 14 */
    w.v.spray.rate_lpha = 20.0f; w.v.spray.swath = 4.0f;
    takeoff(&w);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.2f);
    CHECK(w.v.mode == FC_MODE_LOITER && w.v.mode_refused == 1);
    fc_mission_clear(&w.v.mission);
    fc_survey_ab(&w.v.mission, -6, 15, -6, 55, 12.0f, 4.0f, -1, 3.0f, 4.0f, 3.0f);   /* n -6..2: inside */
    w.in.mode = FC_MODE_LOITER; run(&w, 0.2f);
    w.in.mode = FC_MODE_AUTO; run(&w, 0.2f);
    CHECK(w.v.mode == FC_MODE_AUTO);
    float mr = 1e9f;
    for (int k = (int)(200.0f/DT); k > 0 && w.v.armed; k--) { tick(&w); mr = fminf(mr, room(&w)); }
    if (!quiet) printf("missions    : leaving one refused; inside one flown, closest to fence %.2f m\n", mr);
    CHECK(!w.v.armed && w.v.mission.done && mr > 0.0f && !(w.v.failsafe & FC_FS_FENCE));
}

int main(void)
{
    static const unsigned seeds[] = {2024u, 11u, 42u};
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
