#ifndef FC_ALT_H
#define FC_ALT_H

#include "fc_att.h"

/* Altitude hold: altitude P -> climb-rate PI -> collective thrust, tilt compensated.
 * Altitude and climb are positive UP. */
typedef struct {
    float  kp_pos;                 /* (m/s) per m */
    float  max_climb, max_descend; /* m/s, both positive */
    float  hover;                  /* initial hover thrust guess, 0..1 */
    fc_pid vel;                    /* climb-rate loop; its integrator learns the real hover thrust */
} fc_alt_ctrl;

void  fc_alt_init(fc_alt_ctrl *c, float hover_guess);
/* q: current attitude estimate. freeze_i: pass mixer saturation flag. Returns thrust 0..1. */
float fc_alt_update(fc_alt_ctrl *c, float alt_sp, float alt, float climb,
                    fc_quat q, float dt, int freeze_i);

/* Same, plus a climb-rate feed-forward (m/s): e.g. how fast the terrain below is rising. */
float fc_alt_update_ff(fc_alt_ctrl *c, float alt_sp, float climb_ff, float alt, float climb,
                       fc_quat q, float dt, int freeze_i);

/* Same, but commanded by climb rate (m/s, up positive) instead of altitude. Used for landing. */
float fc_alt_update_rate(fc_alt_ctrl *c, float climb_sp, float climb,
                         fc_quat q, float dt, int freeze_i);

#endif
