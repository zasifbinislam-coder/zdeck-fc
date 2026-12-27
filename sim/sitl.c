/* Software-in-the-loop: the simulated aircraft (tests/harness.h world: physics, noisy sensors,
 * EKF, vehicle, pump/tank, radar) talking MAVLink 2 over UDP, logging to a DataFlash file.
 *
 *   make -C firmware sitl && firmware/sitl [--speedup 10] [--duration 600] [--gcs 127.0.0.1:14550]
 *                                          [--log sitl.bin] [--hills]
 *
 * Sends to the GCS address (QGroundControl listens on 14550 by default) and answers whoever
 * talks to it. The pilot's RC is "present" with sticks centred: arm, take off, set modes and
 * fly missions from the ground station. Position origin: a field near Savar, Dhaka. */
#include "../firmware/tests/harness.h"
#include "../firmware/link/fc_gcs.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define ORIGIN_LAT 23.8580
#define ORIGIN_LON 90.2667
#define ORIGIN_H   12.0

static int sock = -1;
static struct sockaddr_in peer;
static volatile int stop;

static void udp_send(void *ctx, const uint8_t *buf, int len)
{
    (void)ctx;
    sendto(sock, buf, (size_t)len, 0, (struct sockaddr *)&peer, sizeof peer);
}

static float hills(float n, float e) { return 1.5f * sinf(n / 15.0f) * cosf(e / 20.0f) + 0.03f * n; }
static float crop(float n, float e) { return (n > 5.0f || e > 5.0f || n < -5.0f || e < -5.0f) ? 0.7f : 0.0f; }

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void on_sig(int s) { (void)s; stop = 1; }

int main(int argc, char **argv)
{
    double speedup = 1.0, duration = 3600.0;
    const char *gcs = "127.0.0.1:14550", *log_path = "sitl.bin";
    int use_hills = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--speedup") && i + 1 < argc) speedup = atof(argv[++i]);
        else if (!strcmp(argv[i], "--duration") && i + 1 < argc) duration = atof(argv[++i]);
        else if (!strcmp(argv[i], "--gcs") && i + 1 < argc) gcs = argv[++i];
        else if (!strcmp(argv[i], "--log") && i + 1 < argc) log_path = argv[++i];
        else if (!strcmp(argv[i], "--hills")) use_hills = 1;
        else { fprintf(stderr, "usage: %s [--speedup x] [--duration s] [--gcs ip:port] [--log file] [--hills]\n", argv[0]); return 2; }
    }

    /* UDP: any local port; replies go to whoever spoke last */
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in me; memset(&me, 0, sizeof me);
    me.sin_family = AF_INET; me.sin_addr.s_addr = htonl(INADDR_ANY); me.sin_port = 0;
    bind(sock, (struct sockaddr *)&me, sizeof me);
    fcntl(sock, F_SETFL, O_NONBLOCK);
    char host[64]; int port = 14550;
    strncpy(host, gcs, sizeof host - 1); host[sizeof host - 1] = 0;
    char *colon = strchr(host, ':');
    if (colon) { *colon = 0; port = atoi(colon + 1); }
    memset(&peer, 0, sizeof peer);
    peer.sin_family = AF_INET; peer.sin_port = htons((uint16_t)port);
    inet_pton(AF_INET, host, &peer.sin_addr);
    signal(SIGINT, on_sig);

    static world w;
    world_init(&w, 2.5f);
    w.radar_on = 1; w.crop = crop;
    if (use_hills) w.sp.terrain = hills;
    w.v.rtl_alt = 10.0f;

    static fc_log lg;
    fc_log_init(&lg);
    FILE *lf = fopen(log_path, "wb");
    static fc_gcs g;
    fc_gcs_init(&g, &w.v, 1, udp_send, 0);
    fc_gcs_set_origin(&g, ORIGIN_LAT, ORIGIN_LON, ORIGIN_H);
    {
        const char *names[64]; float vals[64]; int n = g.params.n < 64 ? g.params.n : 64;
        for (int i = 0; i < n; i++) { names[i] = g.params.def[i].name; vals[i] = fc_param_get(&g.params, i); }
        fc_log_start(&lg, names, vals, n);
        fc_vec3 z = {0, 0, 0};
        fc_log_ekf_init(&lg, 0, fc_quat_identity(), z, z, H_GB);
        w.log = &lg;
    }
    printf("sitl: MAVLink to %s:%d, %.1fx real time, log %s%s\n", host, port, speedup, log_path, use_hills ? ", hills" : "");
    fflush(stdout);

    fc_gcs_sensors sn; memset(&sn, 0, sizeof sn);
    double t0 = now_s();
    uint8_t buf[2048], lbuf[8192];
    int was_armed = 0;
    while (!stop && w.t < duration) {
        /* the pilot: present, sticks centred, throttle low until armed */
        w.in.throttle = w.v.armed ? 0.5f : 0.0f;
        tick(&w);

        for (;;) {
            struct sockaddr_in from; socklen_t fl = sizeof from;
            ssize_t n = recvfrom(sock, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
            if (n <= 0) break;
            peer = from;
            fc_gcs_receive(&g, &w.v, &w.in, buf, (int)n);
        }
        sn.time_us = (uint64_t)w.i * 2500u;
        fc_geo_from_ned(&g.origin, w.s.pos.x, w.s.pos.y, w.s.pos.z, &sn.lat, &sn.lon, &(double){0});
        sn.h_msl = (float)ORIGIN_H - w.s.pos.z; sn.fix_type = w.gnss_on ? 6 : 0; sn.sats = w.gnss_on ? 24 : 0;
        sn.h_acc = w.gnss_pos_sd; sn.v_acc = 2*w.gnss_pos_sd; sn.vel_acc = w.gnss_vel_sd; sn.batt_a = -1;
        fc_gcs_update(&g, &w.v, &w.in, &sn, DT);

        if (w.v.armed != was_armed) {
            fc_log_text(&lg, sn.time_us, w.v.armed ? "Armed" : "Disarmed");
            was_armed = w.v.armed;
        }
        int ln;
        while ((ln = fc_log_read(&lg, lbuf, sizeof lbuf)) > 0 && lf) fwrite(lbuf, 1, (size_t)ln, lf);

        double ahead = w.t / speedup - (now_s() - t0);
        if (ahead > 0.002) usleep((useconds_t)(ahead * 1e6));
    }
    if (lf) fclose(lf);
    printf("sitl: stopped at t=%.1f s, %u MAVLink messages in, %u bytes out, log records dropped %u\n",
           w.t, g.rx_msgs, g.tx_bytes, lg.dropped);
    return 0;
}
