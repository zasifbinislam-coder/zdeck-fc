#ifndef FC_MISSION_H
#define FC_MISSION_H

/* Waypoint mission with straight-line track following, stop-and-turn at every waypoint (except
 * round a point of interest, where it flies on), and break-point resume. Positions are NED north/east in metres, altitude up. */

#define FC_MAX_WP 400

#define FC_MAX_ROI 8

/* spray, roi, photo: during the leg that ENDS here. roi: 0 none, else keep the nose on
 * m->roi[roi - 1]. photo: metres between pictures, 0 none; the nose is then kept along the leg, so
 * that the wide side of the picture is across it, as survey planners assume. */
typedef struct { float n, e, alt, speed; int spray, roi; float photo; } fc_wp;

typedef enum { FC_END_HOME = 0, FC_END_LAND, FC_END_HOVER } fc_mission_end;

typedef struct {
    fc_wp wp[FC_MAX_WP];
    int   count;
    int   end;           /* fc_mission_end: when done, return home, or land / hover at the last waypoint */
    struct { float n, e; } roi[FC_MAX_ROI];   /* points of interest */
    int   n_roi;

    /* tuning */
    float accept;        /* m: waypoint reached ... */
    float stop_speed;    /* ... and slower than this (m/s): every waypoint is a full stop, so the
                          * next lane starts on its line, not 0.3 m beside it still sliding sideways */
    float decel;         /* m/s^2 used to plan the stop */
    float kp_end;        /* (m/s)/m near the waypoint */
    float k_xt;          /* (m/s)/m cross-track correction */
    float max_xt_speed;  /* m/s */

    /* progress */
    int   active, done, idx;
    float an, ae, a_alt; /* start of the current leg */

    /* break point */
    int   resume_valid, resume_idx, to_resume;
    float r_n, r_e, r_alt;
} fc_mission;

typedef struct {
    float vn, ve;        /* commanded ground velocity */
    float alt;           /* altitude target */
    int   spray;         /* spraying allowed right now */
    float xt;            /* signed cross-track error, m, + = right of track */
    float along, len;    /* progress on the current leg */
    int   aim;           /* 1: keep the nose on (aim_n, aim_e) */
    float aim_n, aim_e;
    float photo;         /* metres between pictures now, 0 none */
} fc_nav;

void fc_mission_init(fc_mission *m);
void fc_mission_clear(fc_mission *m);
int  fc_mission_add(fc_mission *m, float n, float e, float alt, float speed, int spray);
/* A point of interest for waypoints' `roi`: its number (from 1), or 0 if there is no room. */
int  fc_mission_add_roi(fc_mission *m, float n, float e);
void fc_mission_restart(fc_mission *m);
int  fc_mission_can_start(const fc_mission *m);
/* Start, or resume at the saved break point (flies there first with spray off). */
void fc_mission_start(fc_mission *m, float n, float e, float alt);
/* Stop, and save the point (n,e) projected onto the current leg as the break point. */
void fc_mission_pause(fc_mission *m, float n, float e);
/* Returns 1 while running, 0 when finished or not active. */
int  fc_mission_nav(fc_mission *m, float n, float e, float ground_speed, fc_nav *o);

/* A-B spraying: first lane runs A->B, further lanes are offset by `swath` to the right (side=+1)
 * or left (side=-1) until `width` is covered, alternating direction. Returns lane count or -1. */
int  fc_survey_ab(fc_mission *m, float an, float ae, float bn, float be,
                  float width, float swath, int side, float alt, float speed, float transit_speed);

#endif
