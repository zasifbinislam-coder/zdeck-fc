#include "fc_sim.h"
#include <math.h>

#define G 9.80665f

fc_vec3 fc_sim_to_body(fc_quat q, fc_vec3 v)
{
    fc_quat p = {0, v.x, v.y, v.z};
    fc_quat r = fc_quat_mul(fc_quat_mul(fc_quat_conj(q), p), q);
    fc_vec3 o = {r.x, r.y, r.z};
    return o;
}

fc_vec3 fc_sim_to_world(fc_quat q, fc_vec3 v)
{
    fc_quat p = {0, v.x, v.y, v.z};
    fc_quat r = fc_quat_mul(fc_quat_mul(q, p), fc_quat_conj(q));
    fc_vec3 o = {r.x, r.y, r.z};
    return o;
}

void fc_sim_default(fc_sim_params *p)
{
    p->mass = 1.5f; p->arm = 0.177f;
    p->jx = 0.02f; p->jy = 0.02f; p->jz = 0.04f;
    p->tmax = 8.0f; p->kq = 0.016f; p->tau = 0.04f; p->drag = 0.25f;
    p->wind.x = p->wind.y = p->wind.z = 0.0f;
    p->ground = 0; p->terrain = 0;
    p->rpm_max = 200.0f;
    p->liquid = 0.0f; p->slosh_frac = 0.0f; p->slosh_hz = 1.2f; p->slosh_zeta = 0.03f;
    p->slosh_arm = 0.1f; p->slosh_max = 0.1f;
}

void fc_sim_init(const fc_sim_params *p, const fc_mixer *m, fc_sim_state *s, float alt)
{
    fc_vec3 z = {0, 0, 0};
    s->pos = z; s->pos.z = -alt; s->vel = z; s->w = z;
    s->q = fc_quat_identity();
    int parked = p->ground && alt <= (p->terrain ? p->terrain(0.0f, 0.0f) : 0.0f);
    for (int k = 0; k < FC_MAX_MOTORS; k++)
        s->thr[k] = (k < m->n && !parked) ? p->mass * G / (float)m->n : 0.0f;
    s->sf = z; s->sf.z = -G;
    s->touchdown = 0.0f;
    for (int k = 0; k < FC_MAX_MOTORS; k++) {
        s->phase[k] = 1.7f * (float)k;
        s->rotor_hz[k] = p->rpm_max * sqrtf(s->thr[k] / p->tmax);
    }
    s->slosh_r = z; s->slosh_v = z; s->slosh_peak = 0.0f;
}

void fc_sim_step(const fc_sim_params *p, const fc_mixer *m, fc_sim_state *s,
                 const float cmd[FC_MAX_MOTORS], float dt)
{
    float total = 0, tx = 0, ty = 0, tz = 0;
    for (int k = 0; k < m->n; k++) {
        float c = cmd[k] < 0 ? 0 : (cmd[k] > 1 ? 1 : cmd[k]);
        s->thr[k] += (c * p->tmax - s->thr[k]) * dt / (p->tau + dt);   /* first-order lag */
        total += s->thr[k];
        tx += m->roll[k]  * p->arm * s->thr[k];
        ty += m->pitch[k] * p->arm * s->thr[k];
        tz += m->yaw[k]   * p->kq  * s->thr[k];
        s->rotor_hz[k] = p->rpm_max * sqrtf(s->thr[k] / p->tmax);
        s->phase[k] = fmodf(s->phase[k] + 6.28318531f * s->rotor_hz[k] * dt, 6.28318531f);
    }

    /* slosh: spring + damper between the moving liquid and the tank (world horizontal) */
    float ms = p->slosh_frac * p->liquid;
    fc_vec3 fs = {0, 0, 0};                   /* force the tank exerts on the liquid */
    if (ms > 1e-4f) {
        float wn = 6.28318531f * p->slosh_hz, k = ms * wn * wn, c = 2.0f * p->slosh_zeta * ms * wn;
        fs.x = -k * s->slosh_r.x - c * s->slosh_v.x;
        fs.y = -k * s->slosh_r.y - c * s->slosh_v.y;
        /* the liquid pushes back on the tank, below the centre of gravity -> also a torque */
        fc_vec3 back = {-fs.x, -fs.y, 0};
        fc_vec3 fb = fc_sim_to_body(s->q, back);
        tx += -p->slosh_arm * fb.y;
        ty +=  p->slosh_arm * fb.x;
    }

    /* ground surface below the aircraft, NED z */
    const float gz = p->terrain ? -p->terrain(s->pos.x, s->pos.y) : 0.0f;

    /* rotation: J w' = tau - w x (J w). Resting on the ground the legs stop it rotating. */
    int resting = p->ground && s->pos.z >= gz && total < p->mass * G;
    if (resting) {
        s->w.x = s->w.y = s->w.z = 0.0f;
    } else {
        fc_vec3 w = s->w;
        float hx = p->jx * w.x, hy = p->jy * w.y, hz = p->jz * w.z;
        s->w.x += (tx - (w.y*hz - w.z*hy)) / p->jx * dt;
        s->w.y += (ty - (w.z*hx - w.x*hz)) / p->jy * dt;
        s->w.z += (tz - (w.x*hy - w.y*hx)) / p->jz * dt;
        s->q = fc_quat_integrate(s->q, s->w, dt);
    }

    /* translation */
    fc_vec3 tb = {0, 0, -total};
    fc_vec3 f = fc_sim_to_world(s->q, tb);
    f.x -= p->drag * (s->vel.x - p->wind.x);
    f.y -= p->drag * (s->vel.y - p->wind.y);
    f.z -= p->drag * (s->vel.z - p->wind.z);
    fc_vec3 aw = {f.x / p->mass, f.y / p->mass, f.z / p->mass};   /* without gravity */
    if (ms > 1e-4f) {
        /* horizontally the airframe carries everything except the sloshing liquid */
        aw.x = (f.x - fs.x) / (p->mass - ms);
        aw.y = (f.y - fs.y) / (p->mass - ms);
    }
    s->vel.x += aw.x * dt; s->vel.y += aw.y * dt; s->vel.z += (aw.z + G) * dt;
    fc_vec3 v0 = s->vel;

    if (ms > 1e-4f) {
        /* liquid offset relative to the tank: r'' = F/ms - a_tank */
        s->slosh_v.x += (fs.x / ms - aw.x) * dt;
        s->slosh_v.y += (fs.y / ms - aw.y) * dt;
        s->slosh_r.x += s->slosh_v.x * dt;
        s->slosh_r.y += s->slosh_v.y * dt;
        float rm = sqrtf(s->slosh_r.x*s->slosh_r.x + s->slosh_r.y*s->slosh_r.y);
        if (rm > p->slosh_max) {               /* hits the wall: stops there */
            s->slosh_r.x *= p->slosh_max / rm; s->slosh_r.y *= p->slosh_max / rm;
            float vr = (s->slosh_v.x*s->slosh_r.x + s->slosh_v.y*s->slosh_r.y) / p->slosh_max;
            if (vr > 0) {
                s->slosh_v.x -= vr * s->slosh_r.x / p->slosh_max;
                s->slosh_v.y -= vr * s->slosh_r.y / p->slosh_max;
            }
            rm = p->slosh_max;
        }
        if (rm > s->slosh_peak) s->slosh_peak = rm;
    }

    if (p->ground && s->pos.z + s->vel.z * dt >= gz) {
        if (s->vel.z > s->touchdown) s->touchdown = s->vel.z;
        if (s->vel.z > 0.0f) s->vel.z = 0.0f;
        if (total < p->mass * G) {               /* resting: friction holds it */
            s->vel.x = s->vel.y = 0.0f;
            s->w.x = s->w.y = s->w.z = 0.0f;
        }
    }
    s->pos.x += s->vel.x * dt; s->pos.y += s->vel.y * dt; s->pos.z += s->vel.z * dt;
    if (p->ground && s->pos.z > gz) s->pos.z = gz;

    /* The accelerometer feels every force, including the ground stopping the aircraft:
     * the impact shows up as a one-sample spike, and at rest it reads exactly 1 g up. */
    fc_vec3 sfw = { aw.x + (s->vel.x - v0.x) / dt,
                    aw.y + (s->vel.y - v0.y) / dt,
                    aw.z + (s->vel.z - v0.z) / dt };
    s->sf = fc_sim_to_body(s->q, sfw);
}
