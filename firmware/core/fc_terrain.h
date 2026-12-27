#ifndef FC_TERRAIN_H
#define FC_TERRAIN_H

#include "fc_att.h"

/* Terrain following from a downward radar (or lidar).
 *
 * The radar measures the distance to the crop canopy. Instead of flying on that raw distance,
 * this keeps an estimate of the canopy height in the EKF's altitude frame:
 *     ground = altitude - range * cos(tilt)
 * The altitude controller then flies to ground + target height. The EKF altitude is smooth and
 * its slow baro drift cancels out of `ground`, so radar noise and gaps do not reach the motors.
 *
 * Jumps are treated asymmetrically, because the two mistakes do not cost the same:
 *   canopy suddenly HIGHER (bund, taller crop, tree): accepted after jump_up_t (short)  -> climb
 *   canopy suddenly LOWER  (gap in the crop, ditch):  held for jump_dn_t (long) first   -> no dip
 */
typedef struct {
    /* configuration */
    float min_range, max_range;  /* m, valid radar window */
    float max_tilt;              /* rad, readings at more tilt are ignored */
    float tau;                   /* s, smoothing of the canopy estimate */
    float tau_rate;              /* s, smoothing of the canopy rise rate */
    float gate;                  /* m, a change bigger than this is a jump */
    float jump_up_t, jump_dn_t;  /* s a jump must persist before it is believed */
    float timeout;               /* s without a usable reading -> not healthy */

    /* state */
    int      valid;              /* an estimate exists */
    float    ground;             /* canopy height, m up, EKF altitude frame */
    float    rate;               /* m/s the canopy under the aircraft is rising */
    float    agl;                /* last measured height above the canopy, m */
    float    t_since;            /* s since a usable reading (accepted or held) */
    float    t_read;             /* s since the previous usable reading */
    float    jump_t;             /* s the current jump has persisted */
    int      jump_dir;           /* +1 up, -1 down, 0 none */
    unsigned accepted, held, jumps;
} fc_terrain;

void fc_terrain_init(fc_terrain *t);
/* Call every loop. range_new = a new radar reading arrived this loop (range in m, along the
 * body z axis). alt = EKF altitude, m up. */
void fc_terrain_update(fc_terrain *t, float range, int range_new, fc_quat q, float alt, float dt);
/* The estimate is fresh enough to fly on. */
int  fc_terrain_ok(const fc_terrain *t);

#endif
