/* Flight controller on ChibiOS, STM32H743 — bring-up target: ST Nucleo-H743ZI(2) with sensor
 * breakouts on the Zio connectors. The same code moves to our own board (hardware v1) by changing
 * the pin table and the ChibiOS board files.
 *
 * Threads (docs/RTOS_PORT.md):
 *   fast    2 kHz  IMU FIFO -> front end; every 5th tick the 400 Hz control step:
 *                  EKF, vehicle, DShot, pump, logging; at 50 Hz the MAVLink link; at ~100 Hz baro
 *   logger  low    log ring -> microSD (SDMMC1, FatFS) as LOGnnn.BIN, synced every second
 *   monitor low    loop timing report, watchdog (FC_WATCHDOG=1)
 * Only the fast thread touches the EKF, vehicle and link state: no locks.
 *
 * NOT FLOWN, NOT RUN ON HARDWARE: this compiles and links; every peripheral setting here needs
 * checking on the bench (props off). RC: CRSF / ExpressLRS receiver on UART4. Battery: power
 * module analogue outputs on PA3 (voltage) / PC0 (current); the scale factors below are
 * placeholders until the real module is measured with a multimeter. */
#include "ch.h"
#include "hal.h"
#include <string.h>
#include <math.h>

#include "fc_vehicle.h"
#include "fc_ekf.h"
#include "fc_imu.h"
#include "fc_icm42688.h"
#include "fc_ms5611.h"
#include "fc_ubx.h"
#include "fc_range.h"
#include "fc_dshot.h"
#include "fc_geo.h"
#include "fc_gcs.h"
#include "fc_log.h"
#include "fc_crsf.h"
#include "fc_batt.h"
#include "fc_fm25.h"
#include "fc_param_store.h"
#include "ff.h"
#include "chprintf.h"

/* ---------------------------------------------------------------- pins (Nucleo Zio) */
#define LINE_SPI1_SCK   PAL_LINE(GPIOA, 5U)    /* AF5 */
#define LINE_SPI1_MISO  PAL_LINE(GPIOA, 6U)    /* AF5 */
#define LINE_SPI1_MOSI  PAL_LINE(GPIOB, 5U)    /* AF5 (PA7 is taken by Ethernet on the Nucleo) */
#define PORT_CS         GPIOD
#define PAD_IMU_CS      14U                    /* ICM-42688-P */
#define PAD_BARO_CS     15U                    /* MS5611 */
#define PAD_FRAM_CS     11U                    /* FM25V02 parameters (any free pin will do) */
#define LINE_GNSS_TX    PAL_LINE(GPIOD, 5U)    /* USART2 AF7 */
#define LINE_GNSS_RX    PAL_LINE(GPIOD, 6U)
#define LINE_RNG_TX     PAL_LINE(GPIOC, 6U)    /* USART6 AF7: radar / rangefinder */
#define LINE_RNG_RX     PAL_LINE(GPIOC, 7U)
#define LINE_PUMP       PAL_LINE(GPIOD, 12U)   /* TIM4_CH1 AF2 */
#define LINE_CAM        PAL_LINE(GPIOD, 13U)   /* camera shutter: 3.3 V, high for 0.1 s per picture */
#define LINE_RC_RX      PAL_LINE(GPIOD, 0U)    /* UART4 AF8: CRSF receiver TX -> here */
#define LINE_RC_TX      PAL_LINE(GPIOD, 1U)    /* (telemetry back to the receiver: later) */
#define LINE_BATT_V     PAL_LINE(GPIOA, 3U)    /* ADC12_INP15 */
#define LINE_BATT_I     PAL_LINE(GPIOC, 0U)    /* ADC12_INP10 */
#define BATT_V_MULT     18.0f                  /* placeholder: battery V per ADC V (VERIFY) */
#define BATT_A_PER_V    60.0f                  /* placeholder: A per ADC V (VERIFY) */
#define BATT_A_OFFSET   0.0f
/* microSD on SDMMC1, AF12: PC8..PC11 = D0..D3, PC12 = CK, PD2 = CMD (Zio CN8, SD breakout) */
static const ioline_t sd_lines[6] = {
    PAL_LINE(GPIOC, 8U), PAL_LINE(GPIOC, 9U), PAL_LINE(GPIOC, 10U), PAL_LINE(GPIOC, 11U),
    PAL_LINE(GPIOC, 12U), PAL_LINE(GPIOD, 2U)
};
static const ioline_t motor_lines[4] = {       /* TIM1_CH1..4 AF1, DShot600 */
    PAL_LINE(GPIOE, 9U), PAL_LINE(GPIOE, 11U), PAL_LINE(GPIOE, 13U), PAL_LINE(GPIOE, 14U)
};
#define SD_GCS   SD3                           /* USART3 = ST-Link virtual COM port */
#define SD_GNSS  SD2
#define SD_RNG   SD6
#define SD_RC    SD4

#define IMU_HZ      2000
#define LOOP_DIV    5                          /* 400 Hz control */
#define LOOP_DT     (1.0f / 400.0f)

/* ---------------------------------------------------------------- DMA-safe memory */
/* SRAM3, made non-cacheable by the MPU (STM32_NOCACHE_* in mcuconf.h). The CPU stacks are in DTCM,
 * which DMA1/2 cannot reach, so every SPI transfer is copied through these. */
#define NOCACHE __attribute__((section(".nocache"), aligned(32)))
static uint8_t  spi_tx[FC_BUS_MAX + 8] NOCACHE;
static uint8_t  spi_rx[FC_BUS_MAX + 8] NOCACHE;
static uint32_t dshot_buf[FC_DSHOT_DMA_LEN * 4] NOCACHE;
static adcsample_t adc_buf[2] NOCACHE;
static FATFS   sd_fs NOCACHE;                  /* SDMMC's own DMA writes these */
static FIL     log_file NOCACHE;
static uint8_t log_chunk[4096] NOCACHE;

/* ---------------------------------------------------------------- state (fast thread only) */
static fc_vehicle     veh;
static fc_ekf         ekf;
static fc_imu         imu;
static fc_icm42688    icm;
static fc_ms5611      baro;
static fc_ubx_parser  ubx;
static fc_range_tf    rng;
static fc_geo_origin  geo;
static int            geo_ok;
static fc_gcs         gcs;
static fc_log         lg;
static fc_inputs      in;
static fc_gcs_sensors gsens;
static float          motors[FC_MAX_MOTORS];
static int            imu_ok, baro_ok;
static float          baro_p0;
static fc_crsf        crsf;
static fc_rc_map      rcmap;

/* battery: written by the monitor thread (10 Hz), read by the fast thread (single floats) */
static fc_batt          batt;
static volatile float   batt_v, batt_a;

/* timing, read by the monitor thread */
static volatile uint32_t loops, loop_max_us, overruns;
static volatile uint32_t report_max, report_ov;
static volatile int      report_due;

/* logger <-> fast thread: a new log file needs the FMT header at its start */
static volatile int      header_req;           /* logger asks */
static volatile uint32_t header_mark;          /* fast thread: ring position where it starts */
static volatile int      log_opened;           /* tell the ground station */
static char              log_name[16];
static volatile unsigned log_errors;
static int               save_pending;

static inline uint32_t now_us(void) { return (uint32_t)chVTGetSystemTimeX(); }   /* 1 MHz tick */

/* ---------------------------------------------------------------- SPI binding */
static const SPIConfig spi_imu = {
    .circular = false, .slave = false, .data_cb = NULL, .error_cb = NULL,
    .ssport = PORT_CS, .sspad = PAD_IMU_CS,
    .cfg1 = SPI_CFG1_MBR_DIV4 | SPI_CFG1_DSIZE_VALUE(7),       /* 50 MHz / 4 = 12.5 MHz, 8 bit */
    .cfg2 = SPI_CFG2_CPOL | SPI_CFG2_CPHA                      /* mode 3 */
};
static const SPIConfig spi_baro = {
    .circular = false, .slave = false, .data_cb = NULL, .error_cb = NULL,
    .ssport = PORT_CS, .sspad = PAD_BARO_CS,
    .cfg1 = SPI_CFG1_MBR_DIV4 | SPI_CFG1_DSIZE_VALUE(7),
    .cfg2 = SPI_CFG2_CPOL | SPI_CFG2_CPHA
};

static int spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    if (len == 0 || len > sizeof spi_tx) return -1;
    spiAcquireBus(&SPID1);                      /* the buffers are shared too, not just the bus */
    if (tx) memcpy(spi_tx, tx, len); else memset(spi_tx, 0, len);
    spiStart(&SPID1, (const SPIConfig *)ctx);
    spiSelect(&SPID1);
    msg_t r = spiExchange(&SPID1, len, spi_tx, spi_rx);
    spiUnselect(&SPID1);
    if (rx) memcpy(rx, spi_rx, len);
    spiReleaseBus(&SPID1);
    return r == MSG_OK ? 0 : -1;
}

static void bus_delay(void *ctx, uint32_t us) { (void)ctx; chThdSleepMicroseconds(us); }
static uint32_t bus_time(void *ctx) { (void)ctx; return now_us(); }

static const SPIConfig spi_fram = {
    .circular = false, .slave = false, .data_cb = NULL, .error_cb = NULL,
    .ssport = PORT_CS, .sspad = PAD_FRAM_CS,
    .cfg1 = SPI_CFG1_MBR_DIV4 | SPI_CFG1_DSIZE_VALUE(7),
    .cfg2 = SPI_CFG2_CPOL | SPI_CFG2_CPHA
};
static const fc_spi_dev imu_dev  = {(void *)&spi_imu,  spi_xfer, bus_delay, bus_time};
static const fc_spi_dev baro_dev = {(void *)&spi_baro, spi_xfer, bus_delay, bus_time};
static const fc_spi_dev fram_dev = {(void *)&spi_fram, spi_xfer, bus_delay, bus_time};

/* ---------------------------------------------------------------- parameters in FRAM */
static fc_fm25   fram;
static fc_pstore pstore;
static int       fram_ok, params_loaded;
static uint8_t   param_img[FC_PSTORE_SLOT];
static volatile int param_img_len, save_req;   /* fast thread builds the image, monitor writes it */
static int fram_rd(void *c, uint32_t a, uint8_t *o, unsigned n) { (void)c; return fc_fm25_read(&fram, a, o, n); }
static int fram_wr(void *c, uint32_t a, const uint8_t *i, unsigned n) { (void)c; return fc_fm25_write(&fram, a, i, n); }

/* ---------------------------------------------------------------- DShot600 on TIM1, DMA burst */
static const stm32_dma_stream_t *dshot_dma;

static void dshot_init(void)
{
    for (int i = 0; i < 4; i++) palSetLineMode(motor_lines[i], PAL_MODE_ALTERNATE(1) | PAL_STM32_OSPEED_HIGHEST);
    uint32_t arr, tmp[FC_DSHOT_DMA_LEN];
    int ok = fc_dshot_dma(fc_dshot_packet(0, 0, 0), STM32_TIMCLK2, 600, &arr, tmp);
    osalDbgAssert(ok > 0, "TIM1 clock cannot make DShot600");
    (void)ok;
    rccEnableTIM1(true);
    rccResetTIM1();
    TIM1->PSC = 0;
    TIM1->ARR = arr;                           /* fc_dshot_dma gives the ARR value to load */
    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->BDTR = TIM_BDTR_MOE;
    /* each update event: a burst of 4 words through DMAR into CCR1..CCR4 (CCR1 = word 13) */
    TIM1->DCR = (3U << TIM_DCR_DBL_Pos) | (13U << TIM_DCR_DBA_Pos);
    TIM1->DIER = TIM_DIER_UDE;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    chSysLock();
    dshot_dma = dmaStreamAllocI(STM32_DMA_STREAM_ID_ANY, 10, NULL, NULL);
    chSysUnlock();
    osalDbgAssert(dshot_dma != NULL, "no DMA stream for DShot");
    dmaSetRequestSource(dshot_dma, STM32_DMAMUX1_TIM1_UP);
    dmaStreamSetPeripheral(dshot_dma, &TIM1->DMAR);
}

static void dshot_send(const float *m, int armed)
{
    uint32_t arr, one[FC_DSHOT_DMA_LEN];
    dmaStreamDisable(dshot_dma);
    for (int ch = 0; ch < 4; ch++) {
        uint16_t pkt = fc_dshot_packet(fc_dshot_value(armed, m[ch]), 0, 0);
        fc_dshot_dma(pkt, STM32_TIMCLK2, 600, &arr, one);
        for (int b = 0; b < FC_DSHOT_DMA_LEN; b++) dshot_buf[b * 4 + ch] = one[b];
    }
    dmaStreamSetMemory0(dshot_dma, dshot_buf);
    dmaStreamSetTransactionSize(dshot_dma, FC_DSHOT_DMA_LEN * 4);
    dmaStreamSetMode(dshot_dma, STM32_DMA_CR_DIR_M2P | STM32_DMA_CR_MINC | STM32_DMA_CR_PSIZE_WORD |
                                STM32_DMA_CR_MSIZE_WORD | STM32_DMA_CR_PL(3));
    dmaStreamEnable(dshot_dma);
}

/* ---------------------------------------------------------------- pump PWM (servo-style) */
static const PWMConfig pump_pwm = {
    .frequency = 1000000, .period = 20000, .callback = NULL,
    .channels = {{PWM_OUTPUT_ACTIVE_HIGH, NULL}, {PWM_OUTPUT_DISABLED, NULL},
                 {PWM_OUTPUT_DISABLED, NULL}, {PWM_OUTPUT_DISABLED, NULL}},
    .cr2 = 0, .bdtr = 0, .dier = 0
};

/* ---------------------------------------------------------------- serial */
static const SerialConfig ser115k = {115200, 0, USART_CR2_STOP1_BITS, 0};
static const SerialConfig ser_crsf = {420000, 0, USART_CR2_STOP1_BITS, 0};

/* ---------------------------------------------------------------- battery ADC */
static const ADCConversionGroup adc_batt = {
    .circular = false, .num_channels = 2, .end_cb = NULL, .error_cb = NULL,
    .cfgr = ADC_CFGR_RES_12BITS,
    .cfgr2 = 0, .ccr = 0,
    .pcsel = (1U << 15) | (1U << 10),
    .ltr1 = 0, .htr1 = 0x03FFFFFFU, .ltr2 = 0, .htr2 = 0x03FFFFFFU, .ltr3 = 0, .htr3 = 0x03FFFFFFU,
    .awd2cr = 0, .awd3cr = 0,
    .smpr = {0, ADC_SMPR2_SMP_AN15(ADC_SMPR_SMP_384P5) | ADC_SMPR2_SMP_AN10(ADC_SMPR_SMP_384P5)},
    .sqr = {ADC_SQR1_NUM_CH(2) | ADC_SQR1_SQ1_N(15) | ADC_SQR1_SQ2_N(10), 0, 0, 0}
};

static void gcs_send(void *ctx, const uint8_t *buf, int len)
{
    (void)ctx;
    chnWriteTimeout(&SD_GCS, buf, (size_t)len, TIME_IMMEDIATE);   /* never blocks the loop */
}

/* ---------------------------------------------------------------- sensors into the EKF */
static void poll_gnss(void)
{
    uint8_t b[64];
    size_t n;
    while ((n = chnReadTimeout(&SD_GNSS, b, sizeof b, TIME_IMMEDIATE)) > 0) {
        for (size_t i = 0; i < n; i++) {
            if (!fc_ubx_parse(&ubx, b[i]) || ubx.cls != FC_UBX_NAV) continue;
            if (ubx.id == FC_UBX_NAV_PVT) {
                fc_ubx_pvt p;
                if (!fc_ubx_decode_pvt(&ubx, &p)) continue;
                gsens.fix_type = p.carr == 2 ? 6 : (p.carr == 1 ? 5 : p.fix_type);
                gsens.sats = p.num_sv; gsens.lat = p.lat_deg; gsens.lon = p.lon_deg;
                gsens.h_msl = p.h_msl; gsens.h_acc = p.h_acc; gsens.v_acc = p.v_acc; gsens.vel_acc = p.s_acc;
                if (!p.fix_ok || p.fix_type < 3) continue;
                if (!geo_ok) {                 /* first good fix = local origin */
                    fc_geo_init(&geo, p.lat_deg, p.lon_deg, p.h_ell);
                    fc_gcs_set_origin(&gcs, p.lat_deg, p.lon_deg, p.h_ell);
                    geo_ok = 1;
                }
                float pn, pe, pd;
                fc_geo_to_ned(&geo, p.lat_deg, p.lon_deg, p.h_ell, &pn, &pe, &pd);
                fc_vec3 v = {p.vel_n, p.vel_e, p.vel_d};
                float psd = fmaxf(p.h_acc, 0.02f), vsd = fmaxf(p.s_acc, 0.05f);
                const float delay = 0.1f;      /* receiver latency: VERIFY with PPS capture */
                fc_log_ekf_gnss(&lg, now_us(), v, pn, pe, vsd, psd, delay);
                fc_ekf_fuse_gnss_delayed(&ekf, v, pn, pe, vsd, psd, delay);
            } else if (ubx.id == FC_UBX_NAV_RELPOSNED) {
                fc_ubx_relpos r;
                if (!fc_ubx_decode_relpos(&ubx, &r) || !r.heading_valid || r.carr != 2) continue;
                const float mount = 0.0f;      /* antenna baseline angle to the nose: parameter later */
                float yaw = r.heading - mount;
                float sd = fmaxf(r.acc_heading, 0.5f * 0.01745f);
                fc_log_ekf_yaw(&lg, now_us(), yaw, sd);
                fc_ekf_fuse_yaw(&ekf, yaw, sd);
            }
        }
    }
}

static void poll_range(void)
{
    uint8_t b[32];
    size_t n;
    in.range_new = 0;
    while ((n = chnReadTimeout(&SD_RNG, b, sizeof b, TIME_IMMEDIATE)) > 0)
        for (size_t i = 0; i < n; i++) {
            fc_range_sample s;
            if (fc_range_tf_parse(&rng, b[i], now_us(), &s) && s.valid) { in.range_m = s.m; in.range_new = 1; }
        }
}

static void poll_baro(void)
{
    if (!baro_ok || !fc_ms5611_update(&baro)) return;
    if (baro_p0 <= 0.0f) baro_p0 = baro.pressure_pa;          /* height reference = power-on */
    float alt = fc_baro_altitude(baro.pressure_pa, baro_p0);
    fc_log_ekf_baro(&lg, now_us(), alt, 0.3f);
    fc_ekf_fuse_baro(&ekf, alt, 0.3f);
}

static void poll_rc(void)
{
    uint8_t b[64];
    size_t n;
    while ((n = chnReadTimeout(&SD_RC, b, sizeof b, TIME_IMMEDIATE)) > 0)
        for (size_t i = 0; i < n; i++) fc_crsf_parse(&crsf, b[i], now_us());
    fc_rc_apply(&rcmap, crsf.ch_us, crsf.have_ch, now_us() - crsf.t_ch_us, &in);
}

static void poll_gcs(void)
{
    uint8_t b[128];
    size_t n;
    while ((n = chnReadTimeout(&SD_GCS, b, sizeof b, TIME_IMMEDIATE)) > 0)
        fc_gcs_receive(&gcs, &veh, &in, b, (int)n);
}

/* ---------------------------------------------------------------- the 2 kHz / 400 Hz thread */
static THD_WORKING_AREA(wa_fast, 8192);
static THD_FUNCTION(fast_thread, arg)
{
    (void)arg;
    chRegSetThreadName("fast");
    systime_t next = chVTGetSystemTimeX();
    unsigned tick = 0;
    uint32_t t_loop = now_us();
    for (;;) {
        const systime_t prev = next;
        next = chTimeAddX(prev, TIME_US2I(1000000 / IMU_HZ));
        uint32_t t0 = now_us();

        /* ---- IMU: every 500 us ---- */
        if (imu_ok) {
            fc_icm_sample s[8];
            int n = fc_icm42688_read_fifo(&icm, s, 8);
            for (int i = 0; i < n; i++) fc_imu_push(&imu, s[i].gyro, s[i].accel);
        }

        /* ---- control: every 5th tick ---- */
        if (++tick % LOOP_DIV == 0) {
            uint32_t t = now_us();
            if (header_req) {                  /* new log file: header first, then carry on */
                const char *names[48]; float vals[48];
                int np = gcs.params.n < 48 ? gcs.params.n : 48;
                for (int i = 0; i < np; i++) { names[i] = gcs.params.def[i].name; vals[i] = fc_param_get(&gcs.params, i); }
                header_mark = lg.head;
                fc_log_start(&lg, names, vals, np);
                fc_log_ekf_init(&lg, t, ekf.q, ekf.vel, ekf.pos, ekf.bg);  /* replay starts here (covariance not logged) */
                header_req = 0;
            }
            float dt = (float)(t - t_loop) * 1e-6f;
            if (dt <= 0.0f || dt > 0.02f) dt = LOOP_DT;
            t_loop = t;

            fc_vec3 g, a;
            static unsigned imu_gap;
            static int warmed;                 /* latched: the microsecond clock wraps every 71 min */
            if (fc_imu_read(&imu, &g, &a)) {
                imu_gap = 0;
                fc_log_ekf_clip(&lg, t, imu.clip_ratio);
                fc_ekf_set_clipping(&ekf, imu.clip_ratio);
                fc_log_ekf_predict(&lg, t, g, a, dt);
                fc_ekf_predict(&ekf, g, a, dt);
            } else if (imu_gap < 1000u) {
                imu_gap++;
            }
            if (t > 10000000u) warmed = 1;
            if (tick % (LOOP_DIV * 4) == 0) poll_baro();       /* 100 Hz state machine */
            poll_gnss();
            poll_range();

            poll_rc();
            in.batt_v = batt_v;
            in.sensors_ok = imu_ok && baro_ok && warmed && imu_gap < 20u;   /* 50 ms without data */
            in.gnss_ok = fc_ekf_pos_ok(&ekf);
            in.clip_ratio = imu.clip_ratio;
            in.q = ekf.q; in.vel = ekf.vel; in.pos = ekf.pos;
            in.gyro.x = g.x - ekf.bg.x; in.gyro.y = g.y - ekf.bg.y; in.gyro.z = g.z - ekf.bg.z;
            fc_vehicle_update(&veh, &in, dt, motors);
            fc_log_vehicle(&lg, t, &veh, &in, motors, 8);

            dshot_send(motors, veh.armed);
            pwmEnableChannel(&PWMD4, 0, (pwmcnt_t)(1000.0f + 1000.0f * veh.pump));
            palWriteLine(LINE_CAM, veh.cam ? PAL_HIGH : PAL_LOW);

            if (tick % (LOOP_DIV * 8) == 0) {  /* 50 Hz link */
                poll_gcs();
                gsens.time_us = t; gsens.batt_a = batt_a;
                fc_gcs_update(&gcs, &veh, &in, &gsens, LOOP_DT * 8);
                static int hello;
                if (!hello && gcs.t > 3.0f) {
                    hello = 1;
                    fc_gcs_text(&gcs, imu_ok && baro_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_CRITICAL,
                                "H743: IMU %s, baro %s", imu_ok ? "ok" : "FAILED", baro_ok ? "ok" : "FAILED");
                    if (fram_ok) fc_gcs_text(&gcs, MAV_SEVERITY_INFO, "Params: %d loaded from FRAM", params_loaded);
                    else fc_gcs_text(&gcs, MAV_SEVERITY_WARNING, "No FRAM: parameter changes are not kept");
                }
                static unsigned seen_changes; static float quiet;
                if (gcs.param_changes != seen_changes) { seen_changes = gcs.param_changes; quiet = 0.0f; save_pending = 1; }
                else quiet += LOOP_DT * 8;
                if (save_pending && quiet > 1.0f && fram_ok && !save_req) {
                    param_img_len = fc_pstore_image(&gcs.params, pstore.seq + 1, param_img);
                    save_req = 1; save_pending = 0;
                }
                if (log_opened) {
                    log_opened = 0;
                    fc_gcs_text(&gcs, MAV_SEVERITY_INFO, "Logging to %s", log_name);
                }
                if (report_due) {
                    report_due = 0;
                    fc_gcs_text(&gcs, MAV_SEVERITY_INFO, "loop: max %lu us of 2500, %lu overruns",
                                (unsigned long)report_max, (unsigned long)report_ov);
                }
            }
            uint32_t used = now_us() - t0;
            if (used > loop_max_us) loop_max_us = used;
            loops++;
        }

        /* sleep only while the deadline is still ahead. chThdSleepUntil() on a time that has just
         * passed sleeps for the whole 32-bit range, 71 minutes. */
        if (!chVTIsSystemTimeWithin(prev, next)) { overruns++; next = chVTGetSystemTimeX(); }
        else chThdSleepUntilWindowed(prev, next);
    }
}

/* ---------------------------------------------------------------- background */
static THD_WORKING_AREA(wa_logger, 4096);
static THD_FUNCTION(logger_thread, arg)
{
    (void)arg;
    chRegSetThreadName("logger");
    int open = 0;
    systime_t last_sync = chVTGetSystemTimeX();
    for (;;) {
        if (!open) {
            /* no card (yet): keep the ring empty so recording never stalls, retry every 0.5 s */
            while (fc_log_read(&lg, log_chunk, sizeof log_chunk) > 0) { }
            chThdSleepMilliseconds(500);
            if (sdcConnect(&SDCD1) != HAL_SUCCESS) continue;
            if (f_mount(&sd_fs, "/", 1) != FR_OK) { sdcDisconnect(&SDCD1); continue; }
            FILINFO fi;
            int k = 1;
            for (; k < 1000; k++) {
                chsnprintf(log_name, sizeof log_name, "LOG%03d.BIN", k);
                if (f_stat(log_name, &fi) != FR_OK) break;
            }
            if (k == 1000 || f_open(&log_file, log_name, FA_WRITE | FA_CREATE_NEW) != FR_OK) {
                log_errors++; sdcDisconnect(&SDCD1); chThdSleepMilliseconds(5000); continue;
            }
            header_req = 1;
            while (header_req) chThdSleepMilliseconds(1);
            lg.tail = header_mark;             /* drop what came before the header (we own tail) */
            open = 1; log_opened = 1;
            last_sync = chVTGetSystemTimeX();
        }

        /* write in 4 kB pieces; a partial piece at most once a second */
        int since = (int)TIME_I2MS(chVTTimeElapsedSinceX(last_sync));
        if (fc_log_pending(&lg) >= sizeof log_chunk || since >= 1000) {
            int n = fc_log_read(&lg, log_chunk, sizeof log_chunk);
            UINT wr = 0;
            FRESULT r = n > 0 ? f_write(&log_file, log_chunk, (UINT)n, &wr) : FR_OK;
            if (r == FR_OK && since >= 1000) { r = f_sync(&log_file); last_sync = chVTGetSystemTimeX(); }
            if (r != FR_OK || wr != (UINT)n) {   /* card pulled or full: close, start a new file later */
                log_errors++;
                f_close(&log_file);
                f_mount(NULL, "/", 0);
                sdcDisconnect(&SDCD1);
                open = 0;
            }
            continue;
        }
        chThdSleepMilliseconds(20);
    }
}

static THD_WORKING_AREA(wa_monitor, 2048);
static THD_FUNCTION(monitor_thread, arg)
{
    (void)arg;
    chRegSetThreadName("monitor");
#if FC_WATCHDOG
    IWDG1->KR = 0x5555U; IWDG1->PR = 0U; IWDG1->RLR = 160U;   /* ~50 ms at 32 kHz LSI / 4 */
    IWDG1->KR = 0xCCCCU;
#endif
    uint32_t n = 0;
#if FC_WATCHDOG
    uint32_t last = 0;
#endif
    for (;;) {
        chThdSleepMilliseconds(10);
        if (n % 10 == 0 && adcConvert(&ADCD1, &adc_batt, adc_buf, 1) == MSG_OK) {
            const float k = 3.3f / 4095.0f;
            fc_batt_update(&batt, adc_buf[0] * k, adc_buf[1] * k, 0.1f);
            batt_v = batt.v; batt_a = batt.a;
        }
        if (save_req) {
            if (fc_pstore_write_image(&pstore, param_img, param_img_len) != 0) log_errors++;
            save_req = 0;
        }
        uint32_t l = loops;
#if FC_WATCHDOG
        if (l != last) IWDG1->KR = 0xAAAAU;    /* only while the control loop is running */
        last = l;
#endif
        (void)l;
        if (++n % 1000 == 0) {                 /* every 10 s: loop time to the ground station */
            chSysLock();
            report_max = loop_max_us; report_ov = overruns;
            loop_max_us = 0;
            report_due = 1;                    /* sent by the fast thread: the link is not thread safe */
            chSysUnlock();
        }
    }
}

int main(void)
{
    halInit();
    chSysInit();

    /* pins */
    palSetLineMode(LINE_SPI1_SCK,  PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
    palSetLineMode(LINE_SPI1_MISO, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
    palSetLineMode(LINE_SPI1_MOSI, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
    palSetPadMode(PORT_CS, PAD_IMU_CS, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST);
    palSetPadMode(PORT_CS, PAD_BARO_CS, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST);
    palSetPadMode(PORT_CS, PAD_FRAM_CS, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST);
    palSetPad(PORT_CS, PAD_IMU_CS); palSetPad(PORT_CS, PAD_BARO_CS); palSetPad(PORT_CS, PAD_FRAM_CS);
    palSetLineMode(LINE_GNSS_TX, PAL_MODE_ALTERNATE(7)); palSetLineMode(LINE_GNSS_RX, PAL_MODE_ALTERNATE(7));
    palSetLineMode(LINE_RNG_TX, PAL_MODE_ALTERNATE(7));  palSetLineMode(LINE_RNG_RX, PAL_MODE_ALTERNATE(7));
    palSetLineMode(LINE_PUMP, PAL_MODE_ALTERNATE(2));
    palClearLine(LINE_CAM);
    palSetLineMode(LINE_CAM, PAL_MODE_OUTPUT_PUSHPULL);
    palSetLineMode(LINE_RC_RX, PAL_MODE_ALTERNATE(8)); palSetLineMode(LINE_RC_TX, PAL_MODE_ALTERNATE(8));
    for (int i = 0; i < 6; i++)
        palSetLineMode(sd_lines[i], PAL_MODE_ALTERNATE(12) | PAL_STM32_OSPEED_HIGHEST |
                                    (i == 4 ? 0 : PAL_STM32_PUPDR_PULLUP));        /* CK without pull-up */
    palSetLineMode(LINE_BATT_V, PAL_MODE_INPUT_ANALOG); palSetLineMode(LINE_BATT_I, PAL_MODE_INPUT_ANALOG);

    sdStart(&SD_GCS, &ser115k);
    sdStart(&SD_GNSS, &ser115k);               /* receiver must be set to 115200 (VERIFY) */
    sdStart(&SD_RNG, &ser115k);
    sdStart(&SD_RC, &ser_crsf);
    adcStart(&ADCD1, NULL);
    sdcStart(&SDCD1, NULL);
    pwmStart(&PWMD4, &pump_pwm);
    pwmEnableChannel(&PWMD4, 0, 1000);         /* pump off */
    dshot_init();
    dshot_send(motors, 0);                     /* disarmed frames from the start */

    /* core */
    fc_vehicle_init(&veh);
    fc_vec3 z = {0, 0, 0};
    fc_ekf_init(&ekf, fc_quat_identity(), z, z, z);
    fc_imu_init(&imu, (float)IMU_HZ, 80.0f, 20.0f, 0);         /* RPM notch: needs bidirectional DShot */
    fc_imu_set_accel_range(&imu, 16.0f * 9.80665f);
    fc_ubx_init(&ubx);
    fc_crsf_init(&crsf);
    fc_rc_map_default(&rcmap);
    fc_batt_init(&batt, BATT_V_MULT, BATT_A_PER_V, BATT_A_OFFSET);
    fc_range_tf_init(&rng, 0.3f, 30.0f);
    fc_gcs_init(&gcs, &veh, 1, gcs_send, NULL);
    fc_log_init(&lg);
    fc_log_start(&lg, 0, 0, 0);
    fc_log_ekf_init(&lg, 0, ekf.q, ekf.vel, ekf.pos, ekf.bg);
    in.mode = FC_MODE_LOITER;

    /* parameters: defaults above, then what was saved */
    fram_ok = fc_fm25_init(&fram, &fram_dev, 32768) == 0;
    if (fram_ok) {
        pstore.read = fram_rd; pstore.write = fram_wr; pstore.ctx = NULL; pstore.base = 0;
        int skipped;
        params_loaded = fc_pstore_load(&pstore, &gcs.params, &skipped);
    }

    /* sensors */
    imu_ok = fc_icm42688_init(&icm, &imu_dev, IMU_HZ) == 0;
    baro_ok = fc_ms5611_init(&baro, &baro_dev) == 0;

    chThdCreateStatic(wa_fast, sizeof wa_fast, HIGHPRIO - 2, fast_thread, NULL);
    chThdCreateStatic(wa_logger, sizeof wa_logger, LOWPRIO + 2, logger_thread, NULL);
    chThdCreateStatic(wa_monitor, sizeof wa_monitor, LOWPRIO + 4, monitor_thread, NULL);

    for (;;) chThdSleepMilliseconds(1000);
}
