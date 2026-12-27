#include "fc_param.h"
#include <string.h>
#include <math.h>

static void addf(fc_params *p, const char *n, float *f, float scale, float lo, float hi)
{
    fc_param_def d = {n, f, 0, 0, scale, lo, hi};
    if (p->n < (int)(sizeof p->def / sizeof p->def[0])) p->def[p->n++] = d;
}
static void addi(fc_params *p, const char *n, int *i, float lo, float hi)
{
    fc_param_def d = {n, 0, i, 0, 1.0f, lo, hi};
    if (p->n < (int)(sizeof p->def / sizeof p->def[0])) p->def[p->n++] = d;
}
static void addu(fc_params *p, const char *n, unsigned *u, float lo, float hi)
{
    fc_param_def d = {n, 0, 0, u, 1.0f, lo, hi};
    if (p->n < (int)(sizeof p->def / sizeof p->def[0])) p->def[p->n++] = d;
}

void fc_params_bind(fc_params *p, fc_vehicle *v)
{
    const float R2D = 57.2957795f;
    p->n = 0;
    addf(p, "ANGLE_MAX",      &v->max_angle, R2D, 10, 45);          /* deg */
    addf(p, "PILOT_YAW_RATE", &v->max_yaw_rate, R2D, 10, 180);      /* deg/s */
    addf(p, "PILOT_CLIMB",    &v->stick_climb, 1, 0.5f, 5);         /* m/s */
    addf(p, "PILOT_DESCEND",  &v->stick_descend, 1, 0.5f, 3);
    addf(p, "LOIT_SPEED",     &v->loiter_speed, 1, 1, 10);
    addf(p, "RTL_ALT",        &v->rtl_alt, 1, 3, 100);              /* m above home */
    addf(p, "LAND_SPEED",     &v->land_speed, 1, 0.3f, 2);
    addf(p, "LAND_SPEED_LOW", &v->land_speed_final, 1, 0.2f, 1);
    addf(p, "LAND_SLOW_ALT",  &v->land_slow_alt, 1, 1, 10);
    addf(p, "BATT_LOW_V",     &v->batt_low_v, 1, 5, 60);
    addf(p, "BATT_CRIT_V",    &v->batt_crit_v, 1, 5, 60);
    addf(p, "VIBE_LIMIT",     &v->vibe_limit, 1, 0.3f, 1);          /* clipped fraction */
    addf(p, "ALT_KP",         &v->alt.kp_pos, 1, 0.3f, 3);
    addf(p, "ALT_HOVER",      &v->alt.hover, 1, 0.1f, 0.9f);
    addf(p, "POS_KP",         &v->pos.kp_pos, 1, 0.3f, 3);
    addf(p, "POS_MAX_SPEED",  &v->pos.max_speed, 1, 1, 15);
    addf(p, "WP_ACCEPT",      &v->mission.accept, 1, 0.1f, 3);
    addf(p, "WP_DECEL",       &v->mission.decel, 1, 0.5f, 5);
    addf(p, "WP_XT_K",        &v->mission.k_xt, 1, 0.2f, 3);
    addf(p, "SPRAY_RATE",     &v->spray.rate_lpha, 1, 1, 200);      /* L/ha */
    addf(p, "SPRAY_SWATH",    &v->spray.swath, 1, 1, 15);           /* m */
    addf(p, "PUMP_MAX_LPM",   &v->spray.pump_max_lpm, 1, 0.1f, 30);
    addi(p, "TERR_ENABLE",    &v->terrain_follow, 0, 1);
    addf(p, "TERR_MIN_AGL",   &v->terrain_min_agl, 1, 1, 20);
    addf(p, "TERR_KP",        &v->terrain_kp, 1, 0.5f, 3);
    addf(p, "TERR_MAX_RNG",   &v->terrain.max_range, 1, 5, 100);
    addu(p, "FENCE_ENABLE",   &v->fence.enable, 0, 7);              /* 1 polygon, 2 ceiling, 4 radius */
    addf(p, "FENCE_ALT_MAX",  &v->fence.max_alt, 1, 5, 500);
    addf(p, "FENCE_RADIUS",   &v->fence.radius, 1, 10, 5000);
    addf(p, "FENCE_MARGIN",   &v->fence.margin, 1, 0.5f, 20);
}

int fc_param_find(const fc_params *p, const char *name)
{
    for (int i = 0; i < p->n; i++) if (!strncmp(p->def[i].name, name, 16)) return i;
    return -1;
}

float fc_param_get(const fc_params *p, int i)
{
    if (i < 0 || i >= p->n) return 0.0f;
    const fc_param_def *d = &p->def[i];
    if (d->f) return *d->f * d->scale;
    if (d->i) return (float)*d->i;
    return (float)*d->u;
}

int fc_param_set(fc_params *p, int i, float x)
{
    if (i < 0 || i >= p->n || !(x >= p->def[i].min && x <= p->def[i].max)) return 0;   /* also NaN */
    fc_param_def *d = &p->def[i];
    if (d->f) *d->f = x / d->scale;
    else if (d->i) *d->i = (int)lroundf(x);
    else *d->u = (unsigned)lroundf(x);
    return 1;
}
