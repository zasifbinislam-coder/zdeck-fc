/* Real-world disturbances on the spray drone, each flown with and without the firmware's
 * countermeasure, so a test fails if the countermeasure stops working OR stops being needed
 * (a scenario that no longer hurts without protection is not testing anything).
 *   1. rotor vibration       -> 2 kHz IMU front end, low-pass + RPM-tracking notch
 *   2-3. accelerometer clip  -> EKF vibration mode, baro reset, vibration failsafe (Land)
 *   4. compass interference  -> realistic compass trust; compass-motor calibration; GNSS heading
 *   5. liquid slosh          -> none needed in this model (see README) */
#define main mission_main
#include "test_mission.c"
#undef main

/* small motor-driven ag drone: rotors at ~57 Hz in hover, blade pass ~115 Hz */
static void ag_vibration(world *w, float acc, int front_end)
{
    w->sp.rpm_max = 80.0f;
    w->vib_acc = acc; w->vib_gyro = 0.2f;
    w->imu_mode = front_end ? 1 : 0;
}

typedef struct { float motor_step_rms, alt_dev, drift, touchdown; unsigned fs; int disarmed; float t_land; } hover_r;

/* hover in Loiter after take-off; stops early if the aircraft lands itself */
static hover_r hover(world *w, float secs)
{
    hover_r h = {0};
    float h0 = -w->s.pos.z, prev = w->o[0], t0 = w->t;
    double d2 = 0; int n = 0;
    for (int k = (int)(secs / DT); k > 0 && w->v.armed; k--) {
        tick(w);
        float d = w->o[0] - prev; prev = w->o[0]; d2 += d*d; n++;
        h.fs |= w->v.failsafe;
        if (!(h.fs & FC_FS_VIBE)) {               /* before any failsafe landing */
            float ae = fabsf(-w->s.pos.z - h0), pe = home_dist(w);
            if (ae > h.alt_dev) h.alt_dev = ae;
            if (pe > h.drift) h.drift = pe;
        }
    }
    h.motor_step_rms = n ? (float)sqrt(d2 / n) : 0.0f;
    h.disarmed = !w->v.armed;
    h.t_land = w->t - t0;
    h.touchdown = w->s.touchdown;
    return h;
}

/* unprotected heavy-clipping runs that actually ran away, counted over all seeds */
static int bad_runs, bad_total;

/* Under near-total clipping the landing is firmer than a normal one (the vertical velocity
 * estimate is off), measured up to ~1.2 m/s. Landing gear takes ~2 m/s; normal landings stay < 0.8. */
#define VIBE_TOUCHDOWN 1.5f

static void scenarios_d(int quiet)
{
    static world w;

    /* ---- 1. vibration without clipping: what reaches the motors ---- */
    world_init(&w, 1.25f); ag_vibration(&w, 6.0f, 0); takeoff(&w);
    hover_r raw = hover(&w, 20.0f);
    world_init(&w, 1.25f); ag_vibration(&w, 6.0f, 1); takeoff(&w);
    hover_r fe = hover(&w, 20.0f);
    if (!quiet) printf("1 vibration : motor command step rms %.4f raw loop sample -> %.4f with 2 kHz front end + notch "
                       "(hold %.2f m / %.2f m)\n", raw.motor_step_rms, fe.motor_step_rms, raw.drift, fe.drift);
    CHECK(fe.motor_step_rms < 0.1f * raw.motor_step_rms);
    CHECK(raw.motor_step_rms > 0.05f);            /* the vibration really is there */
    CHECK(fe.drift < 0.3f && fe.alt_dev < 0.3f && !fe.fs);

    /* ---- 2. clipping much of the time, but survivable: no failsafe, holds ---- */
    world_init(&w, 1.25f); ag_vibration(&w, 100.0f, 1); takeoff(&w);
    hover_r mid = hover(&w, 40.0f);
    if (!quiet) printf("2 clipping %2.0f%% of samples: alt %.2f m, drift %.2f m, failsafe 0x%x\n",
                       100.0f * w.v.clip_lp, mid.alt_dev, mid.drift, mid.fs);
    CHECK(w.imu.clip_total > 0);
    CHECK(mid.alt_dev < 0.3f && mid.drift < 0.3f && !mid.fs && !mid.disarmed);

    /* ---- 3a. heavy clipping starting in flight (e.g. a damaged prop) ----
     * Unprotected it runs away. Protected, the EKF's vibration mode alone may keep it flying
     * (the clip ratio can stay under the failsafe limit), or the failsafe lands it: either way
     * it must stay where it was and touch down gently. */
    world_init(&w, 1.25f); ag_vibration(&w, 0.0f, 1); w.ekf_vib = 0; w.v.vibe_limit = 2.0f;
    takeoff(&w); w.vib_acc = 150.0f;
    hover_r bad = hover(&w, 40.0f);
    world_init(&w, 1.25f); ag_vibration(&w, 0.0f, 1);
    takeoff(&w); w.vib_acc = 150.0f;
    hover_r prot = hover(&w, 40.0f);
    if (!quiet) printf("3a heavy clip in flight: unprotected: height off %.0f m, drift %.0f m | protected: "
                       "height off %.2f m, drift %.2f m, failsafe 0x%x\n",
                       bad.alt_dev, bad.drift, prot.alt_dev, prot.drift, prot.fs);
    bad_total++;                                       /* chaotic: checked over all seeds in main */
    if (bad.alt_dev > 5.0f || bad.drift > 10.0f) bad_runs++;
    CHECK(prot.alt_dev < 1.0f && prot.drift < 3.0f);
    CHECK(!prot.disarmed || prot.touchdown < VIBE_TOUCHDOWN);

    /* ---- 3c. near-total clipping in flight: the failsafe must land it ----
     * Measured over 12 seeds: disarmed 15-28 s after onset (detection ~5-8 s, then the descent).
     * The descent follows a falling altitude target: with a climb-rate-only descent the biased
     * vertical velocity estimate made it hover for over 90 s in one run. */
    world_init(&w, 1.25f); ag_vibration(&w, 0.0f, 1);
    takeoff(&w); w.vib_acc = 250.0f;
    hover_r fsl = hover(&w, 90.0f);
    if (!quiet) printf("3c near-total clip in flight: VIBE failsafe, disarmed %.1f s after onset, height off %.2f m, "
                       "drift %.2f m, touchdown %.2f m/s\n", fsl.t_land, fsl.alt_dev, fsl.drift, fsl.touchdown);
    CHECK((fsl.fs & FC_FS_VIBE) && fsl.disarmed && fsl.t_land < 45.0f);
    CHECK(fsl.alt_dev < 1.0f && fsl.drift < 3.0f && fsl.touchdown < VIBE_TOUCHDOWN);

    /* ---- 3d. the same vibration already at take-off (pilot climbs 2 s, then centres the stick) ---- */
    world_init(&w, 1.25f); ag_vibration(&w, 250.0f, 1);
    run(&w, 1.0f); w.in.arm = 1; run(&w, 0.5f);
    w.in.throttle = 0.8f; run(&w, 2.0f); w.in.throttle = 0.5f;
    hover_r to = hover(&w, 90.0f);
    if (!quiet) printf("3d near-total clip at take-off: VIBE failsafe, highest %.2f m, disarmed after %.1f s, touchdown %.2f m/s\n",
                       w.max_alt, to.t_land + 2.0f, to.touchdown);
    CHECK((to.fs & FC_FS_VIBE) && to.disarmed && w.max_alt < 10.0f && to.touchdown < VIBE_TOUCHDOWN);

    /* ---- 4. compass interference from motor and pump current (~16 deg at hover) ---- */
    const fc_vec3 kt = {0.15f, 0.12f, 0.10f}, kp = {0.06f, -0.10f, 0.02f};
    const char *names[4] = {"over-trusted compass", "default compass trust", "compass-motor cal", "GNSS heading"};
    for (int c = 0; c < 4; c++) {
        stats st = {0};
        world_init(&w, 2.5f); plan(&w);
        w.mag_k_thr = kt; w.mag_k_pump = kp;
        if (c == 0) { w.mag_sd = 3.0f*D2R; w.mag_div = 8; }
        if (c == 2) compassmot(&w);
        if (c == 3) w.yaw_src = 1;
        takeoff(&w);
        w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
        float ymax = 0, ysum = 0, r, p, y, er, ep, ey; int n = 0; unsigned fs = 0;
        for (int k = (int)(400.0f / DT); k > 0 && w.v.armed; k--) {
            tick(&w); observe(&w, &st); fs |= w.v.failsafe;
            fc_quat_to_euler(w.s.q, &r, &p, &y); fc_quat_to_euler(w.e.q, &er, &ep, &ey);
            float d = fabsf(remainderf(y - ey, 6.2831853f)) / D2R;
            if (d > ymax) ymax = d;
            ysum += d; n++;
        }
        float dose = w.sprayed_l / AREA_HA;
        if (!quiet) printf("4 compass, %-22s: yaw err max %5.1f mean %4.1f deg | %s, cross-track %.2f m, dose %.1f L/ha%s\n",
                           names[c], ymax, ysum / (float)n, w.v.mission.done ? "field done" : "FIELD NOT DONE",
                           st.xt_max, dose, (fs & FC_FS_GNSS) ? " (GNSS rejected -> failsafe)" : "");
        if (c == 0) {
            CHECK(!w.v.mission.done && (fs & FC_FS_GNSS));       /* the failure this all guards against */
        } else {
            CHECK(w.v.mission.done && !fs);
            CHECK(st.xt_max < 0.3f && fabsf(dose - RATE) < 0.1f * RATE);
            CHECK(ysum / (float)n < 1.0f);
            CHECK(ymax < (c == 1 ? 15.0f : 3.0f));
        }
    }

    /* ---- 5. liquid slosh, bare tank, 60 % of the liquid free to move ---- */
    {
        stats st = {0};
        world_init(&w, 2.5f); plan(&w);
        w.sp.slosh_frac = 0.6f; w.sp.slosh_zeta = 0.03f; w.sp.slosh_hz = 1.2f;
        takeoff(&w);
        w.in.mode = FC_MODE_AUTO; run(&w, 0.1f);
        for (int k = (int)(400.0f / DT); k > 0 && w.v.armed; k--) { tick(&w); observe(&w, &st); }
        float dose = w.sprayed_l / AREA_HA;
        if (!quiet) printf("5 slosh     : liquid swung %.2f m (to the tank wall), cross-track %.2f m, dose %.1f L/ha, %s\n",
                           w.s.slosh_peak, st.xt_max, dose, w.v.mission.done ? "field done" : "FIELD NOT DONE");
        CHECK(w.s.slosh_peak > 0.05f);
        CHECK(w.v.mission.done && st.xt_max < 0.3f && fabsf(dose - RATE) < 0.1f * RATE);
    }
}

int main(void)
{
    static const unsigned seeds[] = {2024u, 1u, 7u};
    const int n = (int)(sizeof seeds / sizeof seeds[0]);
    for (int k = 0; k < n; k++) {
        int before = fails;
        seed = seeds[k];
        scenarios_d(k > 0);
        if (fails != before) printf("  ^ failed with noise seed %u\n", seeds[k]);
    }
    printf("unprotected heavy clipping ran away in %d of %d runs\n", bad_runs, bad_total);
    CHECK(2 * bad_runs > bad_total);
    printf("all scenarios repeated with %d noise seeds\n", n);
    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
