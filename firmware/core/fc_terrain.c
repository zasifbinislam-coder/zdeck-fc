#include "fc_terrain.h"
#include <math.h>
#include <string.h>

void fc_terrain_init(fc_terrain *t)
{
    memset(t, 0, sizeof *t);
    t->min_range = 0.3f; t->max_range = 30.0f;
    t->max_tilt = 35.0f * 0.01745329252f;
    t->tau = 0.1f; t->tau_rate = 0.15f;
    t->gate = 0.4f;
    t->jump_up_t = 0.1f;   /* a few readings: one spurious echo is not enough to climb */
    t->jump_dn_t = 1.0f;   /* crop gaps up to ~5 m long at 5 m/s are flown over level */
    t->timeout = 1.0f;
    t->t_since = 1e6f; t->t_read = 1e6f;
}

int fc_terrain_ok(const fc_terrain *t)
{
    return t->valid && t->t_since < t->timeout;
}

void fc_terrain_update(fc_terrain *t, float range, int range_new, fc_quat q, float alt, float dt)
{
    t->t_since += dt; t->t_read += dt;
    if (!range_new) return;

    const float ct = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;   /* cos(tilt) */
    if (!(range >= t->min_range && range <= t->max_range) || ct < cosf(t->max_tilt)) return;

    const float h = range * ct, g = alt - h;
    const float dtr = t->t_read;          /* time since the previous usable reading */
    t->t_read = 0.0f;
    t->agl = h;

    if (!fc_terrain_ok(t)) {              /* first reading, or after a long gap: start fresh */
        t->valid = 1; t->ground = g; t->rate = 0.0f;
        t->jump_t = 0.0f; t->jump_dir = 0;
        t->t_since = 0.0f; t->accepted++;
        return;
    }

    const float inn = g - t->ground;
    if (fabsf(inn) <= t->gate) {
        float a = dtr / (t->tau + dtr);
        float g0 = t->ground;
        t->ground += a * inn;
        float r = (t->ground - g0) / (dtr > 1e-3f ? dtr : 1e-3f);
        t->rate += (r - t->rate) * dtr / (t->tau_rate + dtr);
        if (t->rate >  3.0f) t->rate =  3.0f;
        if (t->rate < -3.0f) t->rate = -3.0f;
        t->jump_t = 0.0f; t->jump_dir = 0;
        t->t_since = 0.0f; t->accepted++;
        return;
    }

    /* a jump: count how long it has lasted (in the same direction) */
    int dir = inn > 0.0f ? 1 : -1;
    if (dir != t->jump_dir) { t->jump_dir = dir; t->jump_t = 0.0f; }
    else                      t->jump_t += dtr;

    if (t->jump_t >= (dir > 0 ? t->jump_up_t : t->jump_dn_t)) {
        t->ground = g; t->rate = 0.0f;    /* real step in the canopy: take it whole */
        t->jump_t = 0.0f; t->jump_dir = 0;
        t->t_since = 0.0f; t->accepted++; t->jumps++;
    } else {
        /* hold: carry on along the slope we were on (a crop gap on a hillside), not flat.
         * (Aiming ahead along the slope to cover controller lag was tried: worse everywhere.) */
        t->ground += t->rate * dtr;
        t->held++;
        t->t_since = 0.0f;
    }
}
