#ifndef FC_SURVEY_H
#define FC_SURVEY_H

#include "fc_mission.h"
#include "fc_poly.h"

/* Spray lanes over a field of any shape (concave too), with no-spray obstacles inside it
 * (house, pond, tree, pole). Lanes are parallel; where an obstacle or a notch of the field splits
 * a lane, the field is cut into cells, each sprayed back and forth on its own, nearest cell next.
 * Every transit (lane to lane, cell to cell) stays inside the field and clear of obstacles. */

typedef struct {
    float swath;          /* m between lanes */
    float heading_deg;    /* lane direction, 0 = north, 90 = east; < 0: along the longest edge */
    float edge_margin;    /* m: lanes stop this far before the field edge / an obstacle */
    int   strict_edge;    /* 1: also stop where any part of the swath would leave the field
                           *    (no drift onto the neighbour; loses some coverage at slanted edges) */
    float obst_margin;    /* m kept between the swath and an obstacle */
    float clearance;      /* m transits keep from field corners and obstacles */
    float alt, speed, transit_speed;
} fc_survey_cfg;

typedef struct {
    int   lanes, cells;
    float spray_m, transit_m;   /* planned path lengths */
    float heading_deg;          /* lane direction used */
} fc_survey_info;

void fc_survey_defaults(fc_survey_cfg *c);

/* Appends to m, starting from (start_n, start_e). Returns the lane count, or
 *  -1 invalid field / obstacle polygon, -2 too many waypoints, -3 a transit found no path. */
int  fc_survey_poly(fc_mission *m, const fc_poly *field, const fc_poly *obst, int n_obst,
                    const fc_survey_cfg *cfg, float start_n, float start_e, fc_survey_info *info);

#endif
