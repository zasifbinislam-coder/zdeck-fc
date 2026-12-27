/* GNSS realism: receiver delay, outage, and a permanent jump. GNSS health given to the vehicle
 * comes from the EKF (fc_ekf_pos_ok), not from the test. */
#include "harness.h"

typedef struct { float pos_max, vel_max, pos_sum; int n; } err;

static void track(const world *w, err *x)
{
    float dp = sqrtf((w->e.pos.x - w->s.pos.x)*(w->e.pos.x - w->s.pos.x) + (w->e.pos.y - w->s.pos.y)*(w->e.pos.y - w->s.pos.y));
    float dv = sqrtf((w->e.vel.x - w->s.vel.x)*(w->e.vel.x - w->s.vel.x) + (w->e.vel.y - w->s.vel.y)*(w->e.vel.y - w->s.vel.y));
    if (dp > x->pos_max) x->pos_max = dp;
    if (dv > x->vel_max) x->vel_max = dv;
    x->pos_sum += dp; x->n++;
}

/* Loiter, full stick north / south / east / west, 3 s each: hard accelerations */
static err shuttle(world *w)
{
    err x = {0};
    const float sticks[4][2] = {{-1, 0}, {1, 0}, {0, 1}, {0, -1}};
    for (int rep = 0; rep < 2; rep++)
        for (int k = 0; k < 4; k++) {
            w->in.pitch = sticks[k][0]; w->in.roll = sticks[k][1];
            for (int n = (int)(3.0f / DT); n > 0; n--) { tick(w); track(w, &x); }
        }
    w->in.pitch = 0; w->in.roll = 0;
    return x;
}

static void scenarios(int quiet)
{
    static world w;

    /* ---- 1. 200 ms receiver delay: compensated vs ignored ---- */
    world_init(&w, 0.0f); w.gnss_delay = 0.2f; w.gnss_comp = 1; w.gnss_pos_sd = 0.3f; w.gnss_vel_sd = 0.1f;
    takeoff(&w);
    unsigned rej0 = w.e.rejects_gnss;
    err c = shuttle(&w);
    unsigned rej_c = w.e.rejects_gnss - rej0;

    world_init(&w, 0.0f); w.gnss_delay = 0.2f; w.gnss_comp = 0; w.gnss_pos_sd = 0.3f; w.gnss_vel_sd = 0.1f;
    takeoff(&w);
    rej0 = w.e.rejects_gnss;
    err u = shuttle(&w);
    unsigned rej_u = w.e.rejects_gnss - rej0;
    if (!quiet) {
        printf("1 delay 200 ms, delay ignored    : pos err max %.2f m mean %.2f m, vel err max %.2f m/s, %u fixes rejected\n",
               u.pos_max, u.pos_sum/(float)u.n, u.vel_max, rej_u);
        printf("  delay 200 ms, delay compensated: pos err max %.2f m mean %.2f m, vel err max %.2f m/s, %u fixes rejected\n",
               c.pos_max, c.pos_sum/(float)c.n, c.vel_max, rej_c);
    }
    CHECK(c.vel_max < 0.5f * u.vel_max);
    CHECK(c.pos_max < 0.6f * u.pos_max);
    CHECK(c.pos_max < 0.6f && c.vel_max < 0.3f);
    CHECK(rej_c == 0);

    /* ---- 2. outage: EKF stops vouching -> AltHold; back -> Loiter allowed again ---- */
    world_init(&w, 0.0f); takeoff(&w);
    w.gnss_on = 0;
    float t_off = w.t, t_flag = -1;
    for (int n = (int)(3.0f / DT); n > 0; n--) { tick(&w); if (t_flag < 0 && !w.in.gnss_ok) t_flag = w.t - t_off; }
    CHECK(w.v.mode == FC_MODE_ALTHOLD && (w.v.failsafe & FC_FS_GNSS));
    w.gnss_on = 1; run(&w, 1.0f);
    CHECK(w.in.gnss_ok);
    w.in.mode = FC_MODE_ALTHOLD; run(&w, 0.2f); w.in.mode = FC_MODE_LOITER; run(&w, 0.5f);
    if (!quiet) printf("2 outage: EKF dropped GNSS health after %.2f s -> %s; recovered, pilot back in %s\n",
                       t_flag, "ALTHOLD", fc_mode_name(w.v.mode));
    CHECK(t_flag > 0.9f && t_flag < 1.2f);
    CHECK(w.v.mode == FC_MODE_LOITER);

    /* ---- 3. GNSS jumps 15 m and stays there: short glitch rejected, permanent shift adopted ---- */
    world_init(&w, 0.0f); takeoff(&w);
    unsigned r0 = w.e.resets_gnss;
    w.gnss_off_n = 15.0f;
    run(&w, 2.0f);
    float est_shift_2s = w.e.pos.x - w.s.pos.x;
    CHECK(fabsf(est_shift_2s) < 0.3f);               /* still trusting the IMU-propagated estimate */
    run(&w, 5.0f);
    float est_shift_7s = w.e.pos.x - w.s.pos.x;
    if (!quiet) printf("3 jump 15 m: after 2 s estimate moved %.2f m (rejecting), after 7 s %.2f m (%u reset), mode %s\n",
                       est_shift_2s, est_shift_7s, w.e.resets_gnss - r0, fc_mode_name(w.v.mode));
    CHECK(w.e.resets_gnss - r0 == 1);
    CHECK(fabsf(est_shift_7s - 15.0f) < 0.5f);
    CHECK(w.v.mode == FC_MODE_ALTHOLD);              /* the vehicle stopped using position meanwhile */

    /* ---- 4. normal RTL landing: touchdown must not make the EKF reject GNSS ---- */
    world_init(&w, 0.0f); takeoff(&w);
    w.in.pitch = -1.0f; run(&w, 4.0f); w.in.pitch = 0; run(&w, 2.0f);
    w.in.mode = FC_MODE_RTL;
    unsigned rj = w.e.rejects_gnss;
    for (int n = (int)(90.0f / DT); n > 0 && w.v.armed; n--) tick(&w);
    if (!quiet) printf("4 RTL landing: %u GNSS fixes rejected around touchdown, landed %.2f m from home\n",
                       w.e.rejects_gnss - rj, home_dist(&w));
    CHECK(!w.v.armed && w.e.rejects_gnss == rj && home_dist(&w) < 1.0f);

    /* ---- 5. GNSS lost during RTL (autonomous): land where it is and disarm, never hover ---- */
    world_init(&w, 0.0f); takeoff(&w);
    w.in.pitch = -1.0f; run(&w, 4.0f); w.in.pitch = 0; run(&w, 2.0f);
    w.in.mode = FC_MODE_RTL; run(&w, 3.0f);
    w.gnss_on = 0; run(&w, 1.5f);
    CHECK(w.v.mode == FC_MODE_LAND);
    for (int n = (int)(60.0f / DT); n > 0 && w.v.armed; n--) tick(&w);
    if (!quiet) printf("5 GNSS lost in RTL: %s, disarmed=%d, touchdown %.2f m/s\n",
                       fc_mode_name(w.v.mode), !w.v.armed, w.s.touchdown);
    CHECK(!w.v.armed && w.s.touchdown < 0.8f);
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
