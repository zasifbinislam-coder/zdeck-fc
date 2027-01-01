#include "fc_mission.h"
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void fc_mission_init(fc_mission *m)
{
    memset(m, 0, sizeof *m);
    m->accept = 0.3f; m->stop_speed = 0.3f; m->decel = 1.5f; m->kp_end = 1.0f;
    m->k_xt = 1.0f; m->max_xt_speed = 2.0f;
}

void fc_mission_clear(fc_mission *m)
{
    m->count = 0; m->end = FC_END_HOME; m->n_roi = 0;
    fc_mission_restart(m);
}

void fc_mission_restart(fc_mission *m)
{
    m->active = 0; m->done = 0; m->idx = 0;
    m->resume_valid = 0; m->to_resume = 0;
}

int fc_mission_add(fc_mission *m, float n, float e, float alt, float speed, int spray)
{
    if (m->count >= FC_MAX_WP || speed <= 0.0f) return 0;
    fc_wp w = {n, e, alt, speed, spray, 0, 0.0f};
    m->wp[m->count++] = w;
    m->done = 0;
    return 1;
}

int fc_mission_add_roi(fc_mission *m, float n, float e)
{
    if (m->n_roi >= FC_MAX_ROI) return 0;
    m->roi[m->n_roi].n = n; m->roi[m->n_roi].e = e;
    return ++m->n_roi;
}

int fc_mission_can_start(const fc_mission *m)
{
    return m->count > 0 && (!m->done || m->resume_valid);
}

void fc_mission_start(fc_mission *m, float n, float e, float alt)
{
    if (!fc_mission_can_start(m)) return;
    m->an = n; m->ae = e; m->a_alt = alt;
    m->to_resume = m->resume_valid;
    m->active = 1;
}

/* the point the current leg ends at */
static fc_wp leg_target(const fc_mission *m)
{
    if (m->to_resume) {
        fc_wp w = {m->r_n, m->r_e, m->r_alt, m->wp[m->resume_idx].speed, 0, m->wp[m->resume_idx].roi, 0.0f};
        return w;
    }
    return m->wp[m->idx];
}

/* Speed to fly through the end of the current leg without stopping, 0 = stop there. Only between
 * two legs that look at a point of interest (an orbit is flown as a ring of short legs), and only
 * for bends below 60 deg. The bend is taken as an arc between the two legs. */
static float through_speed(const fc_mission *m)
{
    if (m->to_resume || m->idx + 1 >= m->count) return 0.0f;
    const fc_wp *b = &m->wp[m->idx], *c = &m->wp[m->idx + 1];
    if (!b->roi || !c->roi || b->spray || c->spray) return 0.0f;
    float an = b->n - m->an, ae = b->e - m->ae, bn = c->n - b->n, be = c->e - b->e;
    float la = sqrtf(an*an + ae*ae), lb = sqrtf(bn*bn + be*be);
    if (la < 0.5f || lb < 0.5f) return 0.0f;
    float co = clampf((an*bn + ae*be) / (la*lb), -1.0f, 1.0f);
    if (co < 0.5f) return 0.0f;
    float half = sqrtf(0.5f*(1.0f - co));                /* sin(bend / 2) */
    float v = half > 1e-3f ? sqrtf(m->decel * fminf(la, lb) / (2.0f*half)) : c->speed;
    return fminf(v, fminf(b->speed, c->speed));
}

void fc_mission_pause(fc_mission *m, float n, float e)
{
    if (!m->active) return;
    m->active = 0;
    if (m->to_resume) return;            /* still on the way back: keep the old break point */

    fc_wp b = m->wp[m->idx];
    float dn = b.n - m->an, de = b.e - m->ae, len = sqrtf(dn*dn + de*de);
    float f = len > 0.05f ? clampf(((n - m->an)*dn + (e - m->ae)*de) / (len*len), 0.0f, 1.0f) : 1.0f;
    m->r_n = m->an + f*dn; m->r_e = m->ae + f*de;
    /* the first leg starts wherever the aircraft was, often on the ground: not a spray height */
    m->r_alt = m->idx == 0 ? b.alt : m->a_alt + f*(b.alt - m->a_alt);
    m->resume_idx = m->idx; m->resume_valid = 1;
}

int fc_mission_nav(fc_mission *m, float n, float e, float gs, fc_nav *o)
{
    memset(o, 0, sizeof *o);
    if (!m->active || m->done) return 0;

    for (int guard = 0; guard < 4; guard++) {
        fc_wp b = leg_target(m);
        float bn = b.n - n, be = b.e - e;
        if (through_speed(m) > 0.0f) {
            /* flying on: turn in a little early, by the way flown while the velocity responds */
            float dn = b.n - m->an, de = b.e - m->ae, len = sqrtf(dn*dn + de*de);
            if ((bn*dn + be*de)/len > fminf(0.3f*gs, 0.4f*len)) break;
            m->an = b.n; m->ae = b.e; m->a_alt = b.alt; m->idx++;
            continue;
        }
        if (sqrtf(bn*bn + be*be) >= m->accept || gs >= m->stop_speed) break;
        gs = 0.0f;   /* a zero-length follow-on leg needs no second stop */

        /* reached: the next leg starts exactly at this waypoint, so lanes stay straight */
        m->an = b.n; m->ae = b.e; m->a_alt = b.alt;
        if (m->to_resume) {
            m->to_resume = 0; m->resume_valid = 0; m->idx = m->resume_idx;
        } else if (++m->idx >= m->count) {
            m->done = 1; m->active = 0;
            return 0;
        }
    }

    fc_wp b = leg_target(m);
    float dn = b.n - m->an, de = b.e - m->ae, len = sqrtf(dn*dn + de*de);
    o->len = len;
    o->photo = b.photo;
    if (!b.roi) {
        /* photo line: nose along it, turned already on the way to its start (or back to it) */
        float pn = dn, pe = de;
        int line = b.photo > 0.0f, next = m->to_resume ? m->resume_idx : m->idx + 1;
        if (!line && next < m->count && m->wp[next].photo > 0.0f && !m->wp[next].roi) {
            line = 1; pn = m->wp[next].n - b.n; pe = m->wp[next].e - b.e;
        }
        float pl = sqrtf(pn*pn + pe*pe);
        if (line && pl > 0.05f) { o->aim = 1; o->aim_n = n + 100.0f*pn/pl; o->aim_e = e + 100.0f*pe/pl; }
    }
    if (b.roi) { o->aim = 1; o->aim_n = m->roi[b.roi - 1].n; o->aim_e = m->roi[b.roi - 1].e; }

    if (len < 0.05f) {                   /* degenerate leg: fly straight to the point */
        float pn = b.n - n, pe = b.e - e, d = sqrtf(pn*pn + pe*pe);
        float v = fminf(b.speed, m->kp_end * d);
        o->vn = d > 1e-3f ? pn/d*v : 0.0f;
        o->ve = d > 1e-3f ? pe/d*v : 0.0f;
        o->alt = b.alt;
        return 1;
    }

    float un = dn/len, ue = de/len;
    float rn = n - m->an, re = e - m->ae;
    float along = rn*un + re*ue;
    float xn = rn - along*un, xe = re - along*ue;
    float rem = len - along;

    float va = fminf(b.speed, fminf(sqrtf(2.0f*m->decel*fabsf(rem)), m->kp_end*fabsf(rem)));
    if (rem < 0.0f) va = -va;
    float vt = through_speed(m);
    if (vt > 0.0f) va = fminf(b.speed, sqrtf(vt*vt + 2.0f*m->decel*fmaxf(rem, 0.0f)));

    float cn = -m->k_xt*xn, ce = -m->k_xt*xe, cm = sqrtf(cn*cn + ce*ce);
    if (cm > m->max_xt_speed) { cn *= m->max_xt_speed/cm; ce *= m->max_xt_speed/cm; }

    o->vn = un*va + cn;
    o->ve = ue*va + ce;
    o->alt = m->a_alt + clampf(along/len, 0.0f, 1.0f) * (b.alt - m->a_alt);
    o->spray = b.spray && along > -0.5f;
    o->xt = -rn*ue + re*un;
    o->along = along;
    return 1;
}

int fc_survey_ab(fc_mission *m, float an, float ae, float bn, float be,
                 float width, float swath, int side, float alt, float speed, float transit_speed)
{
    float dn = bn - an, de = be - ae, len = sqrtf(dn*dn + de*de);
    if (len < 1.0f || swath <= 0.0f || width < 0.0f) return -1;
    float un = dn/len, ue = de/len;
    float pn = (side >= 0 ? 1.0f : -1.0f) * -ue, pe = (side >= 0 ? 1.0f : -1.0f) * un;

    int lanes = (int)ceilf(width/swath - 1e-3f);
    if (lanes < 1) lanes = 1;
    if (m->count + 2*lanes > FC_MAX_WP) return -1;

    for (int i = 0; i < lanes; i++) {
        float on = pn*swath*(float)i, oe = pe*swath*(float)i;
        float sn = (i % 2 ? bn : an) + on, se = (i % 2 ? be : ae) + oe;
        float tn = (i % 2 ? an : bn) + on, te = (i % 2 ? ae : be) + oe;
        fc_mission_add(m, sn, se, alt, transit_speed, 0);
        fc_mission_add(m, tn, te, alt, speed, 1);
    }
    return lanes;
}
