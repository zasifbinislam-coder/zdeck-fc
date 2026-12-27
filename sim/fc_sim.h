#ifndef FC_SIM_H
#define FC_SIM_H

#include "../firmware/core/fc_att.h"

/* 6-DOF multirotor model. World NED, body FRD.
 * Motor geometry is taken from the mixer table, so sim and firmware cannot disagree. */
typedef struct {
    float mass;          /* kg, total, liquid included */
    float arm;           /* m, effective lever arm for a mixer coefficient of 1 */
    float jx, jy, jz;    /* kg m^2 */
    float tmax;          /* N per motor at command 1 */
    float kq;            /* yaw torque per N of thrust, m */
    float tau;           /* motor/prop time constant, s */
    float drag;          /* linear drag, N per m/s of airspeed */
    fc_vec3 wind;        /* NED wind velocity, m/s */
    int   ground;        /* 1 = solid ground (at altitude 0, or at `terrain` if set) */
    float (*terrain)(float n, float e);  /* ground height, m up; NULL = flat at 0 */
    float rpm_max;       /* rotor revolutions per second at full thrust */

    /* liquid slosh: part of the liquid moves as a damped spring-mass in the horizontal plane */
    float liquid;        /* kg of liquid inside `mass` */
    float slosh_frac;    /* fraction of the liquid that sloshes (0 = off) */
    float slosh_hz;      /* natural frequency */
    float slosh_zeta;    /* damping ratio: ~0.03 bare tank, ~0.3 with baffles */
    float slosh_arm;     /* m the tank sits below the centre of gravity */
    float slosh_max;     /* m the liquid can move before it hits the tank wall */
} fc_sim_params;

typedef struct {
    fc_vec3 pos, vel;    /* NED, m and m/s */
    fc_quat q;
    fc_vec3 w;           /* body rate, rad/s */
    float   thr[FC_MAX_MOTORS];      /* actual motor thrust, N */
    float   rotor_hz[FC_MAX_MOTORS]; /* what ESC RPM telemetry would report */
    float   phase[FC_MAX_MOTORS];    /* rotor angle, rad */
    fc_vec3 sf;          /* specific force in body = what an ideal accelerometer reads */
    float   touchdown;   /* hardest ground impact so far, m/s downward */
    fc_vec3 slosh_r, slosh_v;        /* liquid offset from rest, world horizontal */
    float   slosh_peak;  /* largest liquid offset so far, m */
} fc_sim_state;

void    fc_sim_default(fc_sim_params *p);          /* ~1.5 kg quad */
void    fc_sim_init(const fc_sim_params *p, const fc_mixer *m, fc_sim_state *s, float alt);
void    fc_sim_step(const fc_sim_params *p, const fc_mixer *m, fc_sim_state *s,
                    const float cmd[FC_MAX_MOTORS], float dt);
fc_vec3 fc_sim_to_body(fc_quat q, fc_vec3 v_world);
fc_vec3 fc_sim_to_world(fc_quat q, fc_vec3 v_body);

#endif
