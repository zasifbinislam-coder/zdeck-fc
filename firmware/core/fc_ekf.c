#include "fc_ekf.h"
#include <math.h>
#include <string.h>

#define N  FC_EKF_N
#define TH 0
#define VE 3
#define PO 6
#define BG 9
#define BA 12
#define G  9.80665f

static void rot_matrix(fc_quat q, float R[3][3])
{
    R[0][0] = 1 - 2*(q.y*q.y + q.z*q.z); R[0][1] = 2*(q.x*q.y - q.w*q.z); R[0][2] = 2*(q.x*q.z + q.w*q.y);
    R[1][0] = 2*(q.x*q.y + q.w*q.z); R[1][1] = 1 - 2*(q.x*q.x + q.z*q.z); R[1][2] = 2*(q.y*q.z - q.w*q.x);
    R[2][0] = 2*(q.x*q.z - q.w*q.y); R[2][1] = 2*(q.y*q.z + q.w*q.x); R[2][2] = 1 - 2*(q.x*q.x + q.y*q.y);
}

void fc_ekf_init(fc_ekf *e, fc_quat q0, fc_vec3 vel0, fc_vec3 pos0, fc_vec3 gyro_bias0)
{
    memset(e, 0, sizeof *e);
    e->q = fc_quat_norm(q0); e->vel = vel0; e->pos = pos0; e->bg = gyro_bias0;

    e->gyro_nd = 3e-4f; e->accel_nd = 2e-2f;
    e->bg_rw = 2e-5f;   e->ba_rw = 1e-3f;
    e->gate = 5.0f;
    e->t_since_gnss = 1e6f;              /* no fix yet */
    /* 30x on all axes. Tried 100x vertical / 3x horizontal: horizontal accel is biased by
     * clipping too (the tilt offset gets squashed), GNSS was then rejected and it drifted 12 m. */
    e->vib_scale = 30.0f; e->vib_scale_h = 30.0f;
    e->dt_last = 0.0025f;

    for (int i = 0; i < 3; i++) {
        e->P[TH+i][TH+i] = i < 2 ? 0.0027f : 0.03f;   /* 3 deg tilt, 10 deg yaw */
        e->P[VE+i][VE+i] = 0.25f;
        e->P[PO+i][PO+i] = 1.0f;
        e->P[BG+i][BG+i] = 2.5e-5f;                   /* 0.005 rad/s after pre-arm calibration */
        e->P[BA+i][BA+i] = 0.04f;                     /* 0.2 m/s^2 */
    }
}

void fc_ekf_predict(fc_ekf *e, fc_vec3 gyro, fc_vec3 accel, float dt)
{
    float R[3][3];
    rot_matrix(e->q, R);
    float w[3] = {gyro.x - e->bg.x, gyro.y - e->bg.y, gyro.z - e->bg.z};
    float a[3] = {accel.x - e->ba.x, accel.y - e->ba.y, accel.z - e->ba.z};

    /* nominal state */
    float aw[3];
    for (int i = 0; i < 3; i++) aw[i] = R[i][0]*a[0] + R[i][1]*a[1] + R[i][2]*a[2];
    aw[2] += G;
    e->pos.x += e->vel.x*dt + 0.5f*aw[0]*dt*dt;
    e->pos.y += e->vel.y*dt + 0.5f*aw[1]*dt*dt;
    e->pos.z += e->vel.z*dt + 0.5f*aw[2]*dt*dt;
    e->vel.x += aw[0]*dt; e->vel.y += aw[1]*dt; e->vel.z += aw[2]*dt;
    fc_vec3 wv = {w[0], w[1], w[2]};
    e->q = fc_quat_integrate(e->q, wv, dt);

    /* error-state transition Phi = I + F dt */
    static float Phi[N][N], T[N][N];
    memset(Phi, 0, sizeof Phi);
    for (int i = 0; i < N; i++) Phi[i][i] = 1.0f;

    const float wx[3][3] = {{0, -w[2], w[1]}, {w[2], 0, -w[0]}, {-w[1], w[0], 0}};
    const float ax[3][3] = {{0, -a[2], a[1]}, {a[2], 0, -a[0]}, {-a[1], a[0], 0}};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Phi[TH+i][TH+j] -= wx[i][j]*dt;
            float rax = R[i][0]*ax[0][j] + R[i][1]*ax[1][j] + R[i][2]*ax[2][j];
            Phi[VE+i][TH+j] = -rax*dt;
            Phi[VE+i][BA+j] = -R[i][j]*dt;
        }
        Phi[TH+i][BG+i] = -dt;
        Phi[PO+i][VE+i] = dt;
    }

    /* P = Phi P Phi^T + Q */
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            float s = 0;
            for (int k = 0; k < N; k++) s += Phi[i][k]*e->P[k][j];
            T[i][j] = s;
        }
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            float s = 0;
            for (int k = 0; k < N; k++) s += T[i][k]*Phi[j][k];
            e->P[i][j] = s;
        }
    const int vib = e->vib_t > 0.0f;
    if (vib) e->vib_t -= dt;
    for (int i = 0; i < 3; i++) {
        float and = e->accel_nd * (vib ? (i == 2 ? e->vib_scale : e->vib_scale_h) : 1.0f);
        e->P[TH+i][TH+i] += e->gyro_nd*e->gyro_nd*dt;
        e->P[VE+i][VE+i] += and*and*dt;
        e->P[BG+i][BG+i] += e->bg_rw*e->bg_rw*dt;
        e->P[BA+i][BA+i] += e->ba_rw*e->ba_rw*dt;
    }
    for (int i = 0; i < N; i++)
        for (int j = i+1; j < N; j++) {
            float s = 0.5f*(e->P[i][j] + e->P[j][i]);
            e->P[i][j] = e->P[j][i] = s;
        }

    e->hist_head = (e->hist_head + 1) % FC_EKF_HIST;
    e->hist_pos[e->hist_head] = e->pos;
    e->hist_vel[e->hist_head] = e->vel;
    if (e->hist_count < FC_EKF_HIST) e->hist_count++;
    e->dt_last = dt;
    e->t_since_gnss += dt;
    e->t_since_baro += dt;
}

void fc_ekf_set_clipping(fc_ekf *e, float clip_ratio)
{
    if (clip_ratio > 0.0f) e->vib_t = 2.0f;
}

/* Scalar measurement update. apply=0 only evaluates the gate. Returns 1 if inside the gate.
 * freeze=1 would keep attitude and biases out of the correction (Schmidt update). It is not
 * used: tried for accelerometer clipping, the attitude then drifted on gyro alone and the
 * aircraft wandered further than with normal updates. Kept because the update is general. */
static int fuse1(fc_ekf *e, const float H[N], float innov, float r, int apply, int freeze)
{
    float PHt[N], S = r;
    for (int i = 0; i < N; i++) {
        float s = 0;
        for (int j = 0; j < N; j++) s += e->P[i][j]*H[j];
        PHt[i] = s;
    }
    for (int i = 0; i < N; i++) S += H[i]*PHt[i];
    if (!(S > 0.0f) || !(innov*innov <= e->gate*e->gate*S)) return 0;   /* NaN fails both */
    if (!apply) return 1;

    float K[N], dx[N];
    for (int i = 0; i < N; i++) {
        int frozen = freeze && (i < VE || i >= BG);
        K[i] = frozen ? 0.0f : PHt[i]/S;
        dx[i] = K[i]*innov;
    }
    /* P -= K PHt' + PHt K' - K S K'  (equals the usual P -= K PHt' when nothing is frozen) */
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            e->P[i][j] -= K[i]*PHt[j] + PHt[i]*K[j] - K[i]*K[j]*S;

    /* inject the error into the nominal state */
    fc_quat dq = {1.0f, 0.5f*dx[TH], 0.5f*dx[TH+1], 0.5f*dx[TH+2]};
    e->q = fc_quat_norm(fc_quat_mul(e->q, dq));
    e->vel.x += dx[VE]; e->vel.y += dx[VE+1]; e->vel.z += dx[VE+2];
    e->pos.x += dx[PO]; e->pos.y += dx[PO+1]; e->pos.z += dx[PO+2];
    e->bg.x  += dx[BG]; e->bg.y  += dx[BG+1]; e->bg.z  += dx[BG+2];
    e->ba.x  += dx[BA]; e->ba.y  += dx[BA+1]; e->ba.z  += dx[BA+2];

    /* shift the stored history by the same correction, or the next delayed fix would be
     * compared with uncorrected old states and the same error would be fused twice */
    for (int k = 0; k < e->hist_count; k++) {
        fc_vec3 *p = &e->hist_pos[k], *v = &e->hist_vel[k];
        p->x += dx[PO]; p->y += dx[PO+1]; p->z += dx[PO+2];
        v->x += dx[VE]; v->y += dx[VE+1]; v->z += dx[VE+2];
    }
    return 1;
}

static int fuse_idx(fc_ekf *e, int idx, float sign, float innov, float r, int apply)
{
    float H[N] = {0};
    H[idx] = sign;
    return fuse1(e, H, innov, r, apply, 0);
}

int fc_ekf_fuse_gnss(fc_ekf *e, fc_vec3 vel, float pos_n, float pos_e, float vel_sd, float pos_sd)
{
    return fc_ekf_fuse_gnss_delayed(e, vel, pos_n, pos_e, vel_sd, pos_sd, 0.0f);
}

int fc_ekf_fuse_gnss_delayed(fc_ekf *e, fc_vec3 vel, float pos_n, float pos_e,
                             float vel_sd, float pos_sd, float delay)
{
    const float rv = vel_sd*vel_sd, rp = pos_sd*pos_sd;
    /* the reset below takes the values as they are, so they are checked first */
    if (!(isfinite(vel.x) && isfinite(vel.y) && isfinite(vel.z) && isfinite(pos_n) && isfinite(pos_e) &&
          isfinite(rv) && isfinite(rp) && isfinite(delay))) { e->rejects_gnss++; return 0; }

    /* the stored state at the moment the fix describes */
    int back = e->dt_last > 0.0f ? (int)(delay / e->dt_last + 0.5f) : 0;
    if (back > e->hist_count - 1) back = e->hist_count - 1;
    if (back < 0) back = 0;
    int k = (e->hist_head - back + FC_EKF_HIST) % FC_EKF_HIST;
    const fc_vec3 *hp = e->hist_count ? &e->hist_pos[k] : &e->pos;
    const fc_vec3 *hv = e->hist_count ? &e->hist_vel[k] : &e->vel;

    /* First fix, or rejected for too long (then the estimate, not the receiver, is probably wrong):
     * take position and velocity straight from GNSS. */
    if (e->t_since_gnss > 5.0f) {
        float sn = pos_n - hp->x, se = pos_e - hp->y;
        fc_vec3 dv = {vel.x - hv->x, vel.y - hv->y, vel.z - hv->z};
        e->pos.x += sn; e->pos.y += se;
        e->vel.x += dv.x; e->vel.y += dv.y; e->vel.z += dv.z;
        for (int j = 0; j < e->hist_count; j++) {
            e->hist_pos[j].x += sn; e->hist_pos[j].y += se;
            e->hist_vel[j].x += dv.x; e->hist_vel[j].y += dv.y; e->hist_vel[j].z += dv.z;
        }
        for (int i = 0; i < N; i++)
            for (int j = 0; j < 6; j++) e->P[i][VE+j] = e->P[VE+j][i] = 0.0f;
        for (int j = 0; j < 3; j++) { e->P[VE+j][VE+j] = rv; e->P[PO+j][PO+j] = j < 2 ? rp : 1.0f; }
        e->resets_gnss++;
        e->t_since_gnss = 0.0f;
        return 1;
    }

    /* Velocity and position are gated as two separate groups (one bad vertical velocity at
     * touchdown must not throw away a good horizontal position). Each group is checked whole
     * before any of it is fused. Innovations are re-read from the history on every call,
     * because each fusion shifts it. */
    int vel_ok = fuse_idx(e, VE,   1, vel.x - hv->x, rv, 0)
              && fuse_idx(e, VE+1, 1, vel.y - hv->y, rv, 0)
              && fuse_idx(e, VE+2, 1, vel.z - hv->z, rv, 0);
    if (vel_ok) {
        fuse_idx(e, VE,   1, vel.x - hv->x, rv, 1);
        fuse_idx(e, VE+1, 1, vel.y - hv->y, rv, 1);
        fuse_idx(e, VE+2, 1, vel.z - hv->z, rv, 1);
    }
    int pos_ok = fuse_idx(e, PO,   1, pos_n - hp->x, rp, 0)
              && fuse_idx(e, PO+1, 1, pos_e - hp->y, rp, 0);
    if (pos_ok) {
        fuse_idx(e, PO,   1, pos_n - hp->x, rp, 1);
        fuse_idx(e, PO+1, 1, pos_e - hp->y, rp, 1);
        e->t_since_gnss = 0.0f;              /* health follows the horizontal position */
    }
    if (!vel_ok || !pos_ok) e->rejects_gnss++;
    return vel_ok && pos_ok;
}

int fc_ekf_pos_ok(const fc_ekf *e)
{
    return e->t_since_gnss < 1.0f && e->P[PO][PO] + e->P[PO+1][PO+1] < 4.0f;
}

int fc_ekf_fuse_baro(fc_ekf *e, float alt_up, float sd)
{
    if (!isfinite(alt_up) || !isfinite(sd)) { e->rejects_baro++; return 0; }
    if (e->t_since_baro > 2.0f) {
        /* the height estimate has run away from the barometer: start again from it */
        float dz = -alt_up - e->pos.z;
        e->pos.z += dz;
        for (int j = 0; j < e->hist_count; j++) e->hist_pos[j].z += dz;
        for (int i = 0; i < N; i++) {
            e->P[i][PO+2] = e->P[PO+2][i] = 0.0f;
            e->P[i][VE+2] = e->P[VE+2][i] = 0.0f;
        }
        e->P[PO+2][PO+2] = sd*sd;
        e->P[VE+2][VE+2] = 1.0f;          /* vertical velocity is just as suspect */
        e->resets_baro++;
        e->t_since_baro = 0.0f;
        return 1;
    }
    if (!fuse_idx(e, PO+2, -1, alt_up - (-e->pos.z), sd*sd, 1)) { e->rejects_baro++; return 0; }
    e->t_since_baro = 0.0f;
    return 1;
}

int fc_ekf_fuse_yaw(fc_ekf *e, float yaw, float sd)
{
    float r, p, y;
    if (!isfinite(yaw) || !isfinite(sd)) { e->rejects_yaw++; return 0; }
    fc_quat_to_euler(e->q, &r, &p, &y);
    float cp = cosf(p);
    if (fabsf(cp) < 0.2f) return 0;                    /* heading undefined near vertical */
    float innov = yaw - y;
    while (innov >  3.14159265f) innov -= 6.28318531f;
    while (innov < -3.14159265f) innov += 6.28318531f;

    if (!e->yaw_aligned) {          /* the first heading is where we start, however far it is */
        e->q = fc_quat_from_euler(r, p, yaw);
        e->yaw_aligned = 1;
        return 1;
    }

    float H[N] = {0};
    H[TH+1] = sinf(r)/cp;
    H[TH+2] = cosf(r)/cp;
    if (!fuse1(e, H, innov, sd*sd, 1, 0)) { e->rejects_yaw++; return 0; }
    return 1;
}
