#ifndef FC_LOG_H
#define FC_LOG_H

#include <stdint.h>
#include "../core/fc_vehicle.h"
#include "../core/fc_ekf.h"

/* Binary flight log in the ArduPilot "DataFlash" format: self-describing (FMT records first), so
 * MAVExplorer, UAV Log Viewer, plot.ardupilot.org and pymavlink's DFReader open it as is.
 *
 * Writing never blocks: records go into a RAM ring; a background task drains it to the SD card /
 * NOR flash with fc_log_read(). A record that does not fit is dropped whole and counted.
 * One writer context only (the control loop); other tasks hand their records to it.
 *
 * Every EKF input is logged (X* records) at full rate, so a flight can be replayed through the
 * estimator offline and must reproduce the logged state bit for bit (tests/test_log.c). */

/* record types */
enum {
    LOG_FMT = 128, LOG_PARM, LOG_MSG, LOG_MODE,
    LOG_XINI, LOG_XPRD, LOG_XBAR, LOG_XYAW, LOG_XGPS, LOG_XCLP,     /* EKF inputs (replay) */
    LOG_ATT, LOG_POS, LOG_CTUN, LOG_NTUN, LOG_RCIN, LOG_RCOU, LOG_SPRY, LOG_TERR, LOG_FNCE,
    LOG_TYPE_END
};

#ifndef FC_LOG_RING
#define FC_LOG_RING 32768        /* bytes; ~1 s of everything at 400 Hz with margin */
#endif

typedef struct {
    uint8_t  ring[FC_LOG_RING];
    uint32_t head, tail;         /* head: writer, tail: drain */
    unsigned dropped, written;
    int      started;
    unsigned div;                /* loop counter for the decimated vehicle records */
    int      last_mode;
    unsigned last_fs;
} fc_log;

void fc_log_init(fc_log *l);
/* Writes the FMT header and the current parameters (name/value pairs from the caller). */
void fc_log_start(fc_log *l, const char *const *names, const float *values, int n);
/* Generic record: format letters as in the FMT for `type` (after the TimeUS). 0 = dropped. */
int  fc_log_rec(fc_log *l, uint8_t type, uint64_t t_us, ...);
void fc_log_text(fc_log *l, uint64_t t_us, const char *text);
/* Bytes waiting in the ring, and taking them out (for the storage task). */
uint32_t fc_log_pending(const fc_log *l);
int      fc_log_read(fc_log *l, uint8_t *out, int max);

/* EKF inputs, call next to each fc_ekf_* call */
void fc_log_ekf_init(fc_log *l, uint64_t t, fc_quat q, fc_vec3 vel, fc_vec3 pos, fc_vec3 bg);
void fc_log_ekf_predict(fc_log *l, uint64_t t, fc_vec3 gyro, fc_vec3 accel, float dt);
void fc_log_ekf_baro(fc_log *l, uint64_t t, float alt, float sd);
void fc_log_ekf_yaw(fc_log *l, uint64_t t, float yaw, float sd);
void fc_log_ekf_gnss(fc_log *l, uint64_t t, fc_vec3 vel, float n, float e, float vsd, float psd, float delay);
void fc_log_ekf_clip(fc_log *l, uint64_t t, float ratio);
/* Vehicle state after fc_vehicle_update: attitude/position/control at loop_hz/div, mode changes. */
void fc_log_vehicle(fc_log *l, uint64_t t, const fc_vehicle *v, const fc_inputs *in, const float *motors, unsigned div);

/* ---- reading a log back (replay, tests) ---- */
typedef struct {
    const uint8_t *buf; uint32_t len, pos;
    uint8_t  fmt_len[256];
    char     fmt[256][17], name[256][5];
    /* the last record */
    uint8_t  type;
    const uint8_t *payload;
} fc_log_reader;
void  fc_log_reader_init(fc_log_reader *r, const uint8_t *buf, uint32_t len);
int   fc_log_next(fc_log_reader *r);                      /* 1 = a record (FMTs are absorbed) */
/* field i (0 = TimeUS) of the last record, as double */
double fc_log_field(const fc_log_reader *r, int i);

#endif
