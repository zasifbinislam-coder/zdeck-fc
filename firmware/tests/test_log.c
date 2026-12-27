/* Flight log: a whole spray mission logged through the RAM ring into "storage", parsed back,
 * and the EKF replayed from the logged inputs; it must reproduce the logged state exactly.
 * Also: the ring overflowing (storage stalled) drops whole records and the log stays readable.
 * FC_LOG_OUT=<file> writes the log for MAVExplorer / pymavlink. */
#include "harness.h"
#include <stdlib.h>
#include <string.h>

#define STORE_MAX (16u << 20)
static uint8_t store[STORE_MAX];
static uint32_t stored;
static fc_log lg;

static void drain(fc_log *l) { stored += (uint32_t)fc_log_read(l, store + stored, (int)(STORE_MAX - stored)); }

int main(void)
{
    static world w;
    world_init(&w, 2.5f);
    w.radar_on = 1; w.v.terrain_follow = 1;
    fc_log_init(&lg);
    const char *names[] = {"RTL_ALT", "SPRAY_RATE"};
    const float vals[] = {w.v.rtl_alt, 20.0f};
    fc_log_start(&lg, names, vals, 2);
    fc_vec3 z = {0, 0, 0};
    fc_log_ekf_init(&lg, 0, fc_quat_identity(), z, z, H_GB);    /* exactly what world_init used */
    fc_log_text(&lg, 0, "test_log: A-B spray mission, terrain following");
    w.log = &lg;

    fc_survey_ab(&w.v.mission, 10, 0, 40, 0, 8.0f, 4.0f, +1, 2.5f, 4.0f, 3.0f);
    w.v.spray.rate_lpha = 20.0f; w.v.spray.swath = 4.0f;
    w.in.mode = FC_MODE_LOITER; w.in.arm = 0; w.in.throttle = 0;
    for (int k = 0; k < 400; k++) { tick(&w); drain(&lg); }
    w.in.arm = 1;
    for (int k = 0; k < 200; k++) { tick(&w); drain(&lg); }
    w.in.throttle = 0.8f;
    for (int k = 0; k < 6000 && -w.s.pos.z < 5.0f; k++) { tick(&w); drain(&lg); }
    w.in.throttle = 0.5f;
    for (int k = 0; k < 800; k++) { tick(&w); drain(&lg); }
    w.in.mode = FC_MODE_AUTO;
    for (int k = (int)(200.0f/DT); k > 0 && w.v.armed; k--) { tick(&w); drain(&lg); }
    CHECK(!w.v.armed && w.v.mission.done);
    float secs = w.t;
    unsigned dropped = lg.dropped;
    CHECK(dropped == 0);

    /* ---- parse + replay ---- */
    fc_log_reader r; fc_log_reader_init(&r, store, stored);
    unsigned count[256] = {0};
    static fc_ekf e;
    int have_init = 0, pos_n = 0, modes = 0, text = 0;
    double worst = 0;
    while (fc_log_next(&r)) {
        count[r.type]++;
        double f[16];
        for (int i = 0; i < 16 && r.fmt[r.type][i]; i++) f[i] = fc_log_field(&r, i);
        switch (r.type) {
        case LOG_XINI: {
            fc_quat q = {(float)f[1], (float)f[2], (float)f[3], (float)f[4]};
            fc_vec3 v = {(float)f[5], (float)f[6], (float)f[7]}, p = {(float)f[8], (float)f[9], (float)f[10]};
            fc_vec3 b = {(float)f[11], (float)f[12], (float)f[13]};
            fc_ekf_init(&e, q, v, p, b); have_init = 1;
            break;
        }
        case LOG_XPRD: {
            fc_vec3 g = {(float)f[1], (float)f[2], (float)f[3]}, a = {(float)f[4], (float)f[5], (float)f[6]};
            fc_ekf_predict(&e, g, a, (float)f[7]);
            break;
        }
        case LOG_XBAR: fc_ekf_fuse_baro(&e, (float)f[1], (float)f[2]); break;
        case LOG_XYAW: fc_ekf_fuse_yaw(&e, (float)f[1], (float)f[2]); break;
        case LOG_XCLP: fc_ekf_set_clipping(&e, (float)f[1]); break;
        case LOG_XGPS: {
            fc_vec3 v = {(float)f[1], (float)f[2], (float)f[3]};
            fc_ekf_fuse_gnss_delayed(&e, v, (float)f[4], (float)f[5], (float)f[6], (float)f[7], (float)f[8]);
            break;
        }
        case LOG_POS: {                                   /* logged after the same loop's EKF calls */
            double d[6] = {f[1] - e.pos.x, f[2] - e.pos.y, f[3] - e.pos.z, f[4] - e.vel.x, f[5] - e.vel.y, f[6] - e.vel.z};
            for (int i = 0; i < 6; i++) if (fabs(d[i]) > worst) worst = fabs(d[i]);
            pos_n++;
            break;
        }
        case LOG_MODE: modes++; break;
        case LOG_MSG: text++; break;
        }
    }
    printf("logged     : %.0f s of flight, %u records, %.2f MB (%.0f kB/s), none dropped; FMT for %d types\n",
           secs, lg.written, stored / 1048576.0, stored / 1024.0 / secs, LOG_TYPE_END - LOG_PARM + 1);
    printf("             XPRD %u  XGPS %u  XBAR %u  ATT %u  TERR %u  SPRY %u  MODE %u  PARM %u\n",
           count[LOG_XPRD], count[LOG_XGPS], count[LOG_XBAR], count[LOG_ATT], count[LOG_TERR],
           count[LOG_SPRY], count[LOG_MODE], count[LOG_PARM]);
    printf("replay     : EKF re-run from the log; %d position/velocity samples, largest difference %.3g\n", pos_n, worst);
    CHECK(have_init && pos_n > 1000 && worst == 0.0);
    CHECK(count[LOG_XPRD] == (unsigned)w.i && count[LOG_PARM] == 2 && text == 1 && modes >= 3);

    const char *path = getenv("FC_LOG_OUT");
    if (path) {
        FILE *fp = fopen(path, "wb");
        if (fp) { fwrite(store, 1, stored, fp); fclose(fp); printf("written to %s\n", path); }
    }

    /* ---- storage stalls: the ring fills, whole records are dropped, the log stays readable ---- */
    fc_log_init(&lg);
    fc_log_start(&lg, names, vals, 2);
    stored = 0; drain(&lg);
    for (int k = 0; k < 4000; k++) {
        fc_vec3 g = {0.01f*(float)k, 0, 0}, a = {0, 0, -9.8f};
        fc_log_ekf_predict(&lg, (uint64_t)k, g, a, DT);
        if (k < 1000 || k > 3000) drain(&lg);                  /* stalled for 2000 records */
    }
    drain(&lg);
    fc_log_reader_init(&r, store, stored);
    unsigned n = 0, bad = 0; double last = -1;
    while (fc_log_next(&r)) {
        if (r.type != LOG_XPRD) continue;
        n++;
        double t = fc_log_field(&r, 0), gx = fc_log_field(&r, 1);
        if (t <= last || fabs(gx - 0.01*t) > 1e-3) bad++;
        last = t;
    }
    printf("overflow   : storage stalled for 2000 records: %u dropped and counted, %u read back, %u damaged\n",
           lg.dropped, n, bad);
    CHECK(lg.dropped > 0 && n + lg.dropped == 4000 && bad == 0);

    printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
    return fails != 0;
}
