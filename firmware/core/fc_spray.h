#ifndef FC_SPRAY_H
#define FC_SPRAY_H

#include "fc_core.h"

/* Spray-rate control. Flow target follows ground speed so the dose per hectare stays constant
 * while the aircraft accelerates, slows and stops. The flow meter closes the loop; a pump that
 * runs while the meter sees almost nothing means the tank is dry. */
typedef struct {
    float rate_lpha;     /* target dose, L/ha */
    float swath;         /* m */
    float pump_max_lpm;  /* nominal pump flow at full command */

    fc_pid pid;          /* flow error (L/min) -> pump command correction */
    float tank_l;        /* estimated liquid left (integrated flow meter) */
    float dispensed_l;
    float target_lpm, pump;
    float dry_t;
    int   empty;
} fc_spray;

void  fc_spray_init(fc_spray *s, float rate_lpha, float swath, float pump_max_lpm);
void  fc_spray_refill(fc_spray *s, float liters);
/* Returns pump command 0..1. */
float fc_spray_update(fc_spray *s, int on, float ground_speed, float flow_lpm, float dt);

#endif
