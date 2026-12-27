#ifndef FC_ATT_H
#define FC_ATT_H

#include "fc_core.h"

/* Quaternion w,x,y,z. Body frame FRD, world NED. */
typedef struct { float w, x, y, z; } fc_quat;

fc_quat fc_quat_identity(void);
fc_quat fc_quat_mul(fc_quat a, fc_quat b);
fc_quat fc_quat_conj(fc_quat q);
fc_quat fc_quat_norm(fc_quat q);
fc_quat fc_quat_from_euler(float roll, float pitch, float yaw);
void    fc_quat_to_euler(fc_quat q, float *roll, float *pitch, float *yaw);
/* integrate body angular rate (rad/s) over dt */
fc_quat fc_quat_integrate(fc_quat q, fc_vec3 gyro, float dt);

/* Attitude P controller -> body rate setpoint (rad/s).
 * Quaternion error, shortest path; roll/pitch gain kp_rp, yaw gain kp_y;
 * per-axis rate limits. */
typedef struct {
    float kp_rp, kp_y;
    float max_rate_rp, max_rate_y;
} fc_att_ctrl;

fc_vec3 fc_att_rate_setpoint(const fc_att_ctrl *c, fc_quat q_meas, fc_quat q_des);

#endif
