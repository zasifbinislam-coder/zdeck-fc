#ifndef FC_CORE_H
#define FC_CORE_H

/* Portable flight-control core. No hardware dependencies. */

typedef struct { float x, y, z; } fc_vec3;

typedef struct {
    float kp, ki, kd;
    float i_limit;      /* integrator clamp */
    float out_limit;    /* output clamp */
    float d_lpf_alpha;  /* 0..1, derivative low-pass */
    float integ, prev_meas, d_filt;
    int   init;
} fc_pid;

void  fc_pid_init(fc_pid *p, float kp, float ki, float kd,
                  float i_limit, float out_limit, float d_lpf_alpha);
void  fc_pid_reset(fc_pid *p);
/* D on measurement (no setpoint kick). Pass freeze_i=1 when mixer saturated. */
float fc_pid_update(fc_pid *p, float setpoint, float meas, float dt, int freeze_i);

/* Motor mixer: roll/pitch/yaw in [-1,1], thrust in [0,1]. Outputs in [0,1].
 * Saturation handling: shifts thrust to preserve attitude authority (airmode-like). */
#define FC_MAX_MOTORS 8
typedef struct {
    int   n;
    float roll[FC_MAX_MOTORS], pitch[FC_MAX_MOTORS], yaw[FC_MAX_MOTORS];
} fc_mixer;

void fc_mixer_quad_x(fc_mixer *m);
void fc_mixer_hexa_x(fc_mixer *m);
/* returns 1 if saturation occurred (use to freeze integrators) */
int  fc_mixer_run(const fc_mixer *m, float roll, float pitch, float yaw,
                  float thrust, float out[FC_MAX_MOTORS]);

#endif
