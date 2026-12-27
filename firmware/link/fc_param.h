#ifndef FC_PARAM_H
#define FC_PARAM_H

#include "../core/fc_vehicle.h"

/* Named, range-checked settings of one vehicle, for the ground station (MAVLink PARAM_*) and for
 * storage (FRAM). All are exchanged as float; integer settings are rounded. Names <= 16 chars. */

typedef struct {
    const char *name;
    float      *f;          /* exactly one of f / i / u is set */
    int        *i;
    unsigned   *u;
    float       scale;      /* shown value = stored value * scale (e.g. rad -> deg) */
    float       min, max;   /* shown units */
} fc_param_def;

typedef struct {
    fc_param_def def[48];
    int          n;
} fc_params;

void  fc_params_bind(fc_params *p, fc_vehicle *v);
int   fc_param_find(const fc_params *p, const char *name);     /* index or -1 */
float fc_param_get(const fc_params *p, int idx);
/* 1 = set; 0 = out of range or unknown (value unchanged) */
int   fc_param_set(fc_params *p, int idx, float value);

#endif
