#ifndef FC_GEO_H
#define FC_GEO_H

/* WGS-84 latitude/longitude/height <-> local NED metres around an origin (home / EKF origin).
 * North/east are the tangent plane at the origin (no map-projection scale error: < 1 mm over
 * 2 km); down is minus the height difference, so "altitude" stays height above the ellipsoid
 * and does not dip with the Earth's curvature. Latitude/longitude in double, local in float. */

typedef struct {
    double lat0, lon0, h0;       /* deg, deg, m */
    double x0, y0, z0;           /* origin in ECEF, m */
    double R[3][3];              /* ECEF -> NED rotation */
} fc_geo_origin;

void fc_geo_init(fc_geo_origin *o, double lat_deg, double lon_deg, double h);
void fc_geo_to_ned(const fc_geo_origin *o, double lat_deg, double lon_deg, double h,
                   float *n, float *e, float *d);
void fc_geo_from_ned(const fc_geo_origin *o, float n, float e, float d,
                     double *lat_deg, double *lon_deg, double *h);

#endif
