#ifndef FC_POS_H
#define FC_POS_H

#include "fc_att.h"

/* Horizontal position hold (Loiter): position P -> velocity PI -> acceleration ->
 * desired attitude (thrust direction + yaw). World NED. The velocity integrators
 * learn the steady wind. */
typedef struct {
    float  kp_pos;       /* (m/s) per m */
    float  max_speed;    /* m/s */
    float  max_tilt;     /* rad */
    fc_pid vn, ve;       /* velocity loops, output m/s^2 */
} fc_pos_ctrl;

void    fc_pos_init(fc_pos_ctrl *c);
/* Position target -> desired attitude. Only x (north) and y (east) of pos_sp/pos/vel are used. */
fc_quat fc_pos_update(fc_pos_ctrl *c, fc_vec3 pos_sp, fc_vec3 pos, fc_vec3 vel, float yaw_sp, float dt);
/* Velocity target -> desired attitude (used by missions and by pilot stick input). */
fc_quat fc_pos_update_vel(fc_pos_ctrl *c, float vn_sp, float ve_sp, fc_vec3 vel, float yaw_sp, float dt);

#endif
