#ifndef FC_POLY_H
#define FC_POLY_H

/* Plane geometry for fields and fences. Points are local north/east in metres.
 * Polygons are simple (no self-crossing), either winding, closed implicitly. */

#define FC_POLY_MAX 48

typedef struct { float n, e; } fc_pt;
typedef struct { fc_pt v[FC_POLY_MAX]; int n; } fc_poly;

int   fc_poly_add(fc_poly *p, float n, float e);           /* 0 if full */
float fc_poly_area(const fc_poly *p);                       /* signed, m^2 */
/* At least 3 vertices, some area, no edge crossing another. */
int   fc_poly_valid(const fc_poly *p);
int   fc_poly_inside(const fc_poly *p, fc_pt q);            /* strictly decided, boundary either way */
/* Distance to the boundary: positive inside, negative outside. */
float fc_poly_sdist(const fc_poly *p, fc_pt q);

/* Free space = inside `incl` (NULL: everywhere) and outside every polygon of `excl`. */
typedef struct {
    const fc_poly *incl;
    const fc_poly *excl;
    int            n_excl;
} fc_region;

/* The straight segment a-b stays in free space (touching a boundary is allowed). */
int   fc_region_seg_ok(const fc_region *r, fc_pt a, fc_pt b);
int   fc_region_inside(const fc_region *r, fc_pt q);
/* Signed distance to the nearest boundary of the free space: + inside it, - outside. */
float fc_region_sdist(const fc_region *r, fc_pt q);

/* Shortest path a -> b through free space. Bends only at corners that stick into the free space
 * (reflex corners of incl, convex corners of excl), each pushed `clearance` m away from them.
 * Writes the bends and then b into out (a is not written). Returns the number of points written,
 * or -1 if a or b is not free or no path exists within max points. */
int   fc_region_path(const fc_region *r, fc_pt a, fc_pt b, float clearance, fc_pt *out, int max);

#endif
