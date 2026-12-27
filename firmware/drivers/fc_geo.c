#include "fc_geo.h"
#include <math.h>

#define WGS_A  6378137.0
#define WGS_F  (1.0 / 298.257223563)
#define WGS_E2 (WGS_F * (2.0 - WGS_F))
#define D2R    0.017453292519943295

static void to_ecef(double lat, double lon, double h, double *x, double *y, double *z)
{
    double sp = sin(lat*D2R), cp = cos(lat*D2R);
    double N = WGS_A / sqrt(1.0 - WGS_E2*sp*sp);
    *x = (N + h) * cp * cos(lon*D2R);
    *y = (N + h) * cp * sin(lon*D2R);
    *z = (N * (1.0 - WGS_E2) + h) * sp;
}

static void from_ecef(double x, double y, double z, double *lat, double *lon, double *h)
{
    double p = sqrt(x*x + y*y), phi = atan2(z, p * (1.0 - WGS_E2)), hh = 0.0;
    for (int i = 0; i < 6; i++) {                 /* converges to < 1e-12 rad near the surface */
        double sp = sin(phi), N = WGS_A / sqrt(1.0 - WGS_E2*sp*sp);
        hh = p / cos(phi) - N;
        phi = atan2(z, p * (1.0 - WGS_E2 * N / (N + hh)));
    }
    *lat = phi / D2R; *lon = atan2(y, x) / D2R; *h = hh;
}

void fc_geo_init(fc_geo_origin *o, double lat, double lon, double h)
{
    o->lat0 = lat; o->lon0 = lon; o->h0 = h;
    to_ecef(lat, lon, h, &o->x0, &o->y0, &o->z0);
    double sp = sin(lat*D2R), cp = cos(lat*D2R), sl = sin(lon*D2R), cl = cos(lon*D2R);
    o->R[0][0] = -sp*cl; o->R[0][1] = -sp*sl; o->R[0][2] =  cp;
    o->R[1][0] = -sl;    o->R[1][1] =  cl;    o->R[1][2] =  0;
    o->R[2][0] = -cp*cl; o->R[2][1] = -cp*sl; o->R[2][2] = -sp;
}

/* tangent-plane NED of the point (lat, lon) taken at the origin's height */
static void plane(const fc_geo_origin *o, double lat, double lon, double ned[3])
{
    double x, y, z;
    to_ecef(lat, lon, o->h0, &x, &y, &z);
    x -= o->x0; y -= o->y0; z -= o->z0;
    for (int i = 0; i < 3; i++) ned[i] = o->R[i][0]*x + o->R[i][1]*y + o->R[i][2]*z;
}

void fc_geo_to_ned(const fc_geo_origin *o, double lat, double lon, double h, float *n, float *e, float *d)
{
    double v[3];
    plane(o, lat, lon, v);
    *n = (float)v[0]; *e = (float)v[1]; *d = (float)(o->h0 - h);
}

void fc_geo_from_ned(const fc_geo_origin *o, float n, float e, float d, double *lat, double *lon, double *h)
{
    /* find the point at the origin's height whose tangent-plane position is (n, e):
     * walk along the plane normal until the geodetic height matches */
    double dn = n, de = e, dd = (dn*dn + de*de) / (2.0 * 6371000.0), hh = o->h0;
    for (int i = 0; i < 4; i++) {
        double x = o->x0 + o->R[0][0]*dn + o->R[1][0]*de + o->R[2][0]*dd;
        double y = o->y0 + o->R[0][1]*dn + o->R[1][1]*de + o->R[2][1]*dd;
        double z = o->z0 + o->R[0][2]*dn + o->R[1][2]*de + o->R[2][2]*dd;
        from_ecef(x, y, z, lat, lon, &hh);
        dd += hh - o->h0;
    }
    *h = o->h0 - d;
}
