#ifndef FC_FENCE_H
#define FC_FENCE_H

#include "fc_att.h"
#include "fc_poly.h"
#include "fc_mission.h"

/* Geofence: an allowed area (the field plus a buffer), no-fly areas inside it (houses, road,
 * power line), a ceiling and a maximum distance from home.
 *
 *   before:  arming refused outside the fence; a mission that leaves it is refused
 *   during:  Loiter stops the pilot `margin` inside it and slides along it;
 *            the climb is stopped `margin` below the ceiling
 *   breach:  (wind, AltHold/Stabilize, bad tracking) -> RTL along a route that stays inside
 *            the fence and around the no-fly areas; Land if RTL is impossible
 */

#define FC_FENCE_MAX_EXCL 4

#define FC_FENCE_POLY    1u    /* allowed polygon + no-fly polygons */
#define FC_FENCE_ALT     2u    /* ceiling above home */
#define FC_FENCE_RADIUS  4u    /* distance from home */

typedef struct {
    unsigned enable;                       /* FC_FENCE_* */
    fc_poly  incl;                         /* allowed area; fewer than 3 points = none */
    fc_poly  excl[FC_FENCE_MAX_EXCL];
    int      n_excl;
    float    max_alt;                      /* m above home */
    float    radius;                       /* m from home */
    float    margin;                       /* m the pilot is held inside */
} fc_fence;

void     fc_fence_init(fc_fence *f);
/* Horizontal room left: + = this far inside every horizontal limit, - = outside. */
float    fc_fence_room(const fc_fence *f, fc_vec3 home, float n, float e);
/* Which limits pos is beyond right now (FC_FENCE_* bits, 0 = inside). Altitude is up. */
unsigned fc_fence_breach(const fc_fence *f, fc_vec3 home, float n, float e, float alt);
/* The straight line from (n0, e0) to (n1, e1) stays inside, and its end is `margin` inside. */
int      fc_fence_line_ok(const fc_fence *f, fc_vec3 home, float n0, float e0, float n1, float e1);
/* Every leg of the mission, starting at (n, e) [and via the break point if resuming], stays
 * inside, and no waypoint is above the ceiling. */
int      fc_fence_mission_ok(const fc_fence *f, fc_vec3 home, const fc_mission *m, float n, float e);
/* Route from a to b inside the fence, around no-fly areas. If a is outside, the route starts at
 * the nearest point back inside. Returns points written (b last), or -1: fly straight. */
int      fc_fence_route(const fc_fence *f, fc_pt a, fc_pt b, fc_pt *out, int max);

#endif
