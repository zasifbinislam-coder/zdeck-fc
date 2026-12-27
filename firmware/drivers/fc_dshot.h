#ifndef FC_DSHOT_H
#define FC_DSHOT_H

#include <stdint.h>

/* DShot ESC protocol.
 * Frame: 11-bit value (0 = stop, 1..47 commands, 48..2047 throttle), 1 telemetry-request bit,
 * 4-bit CRC; sent MSB first. Bidirectional DShot inverts the CRC (and the line: idle high)
 * and the ESC answers with a GCR-coded eRPM frame, which feeds the RPM notch filter. */

#define FC_DSHOT_DMA_LEN 18      /* 16 bits + 2 zero slots so the line rests between frames */

uint16_t fc_dshot_value(int armed, float throttle);                  /* 0..1 -> 0 / 48..2047 */
uint16_t fc_dshot_packet(uint16_t value, int telemetry, int bidir);
/* Unpack a frame (used by tests and an ESC emulator). Returns 1 if the CRC matches. */
int      fc_dshot_unpack(uint16_t pkt, int bidir, uint16_t *value, int *telemetry);

/* Timer compare values for one frame driven by DMA into the CCR (PWM mode 1, ARR = *arr).
 * 1 = 75 % high, 0 = 37.5 % high. kbit: 150 / 300 / 600 / 1200. Returns entries or -1 if the
 * timer clock cannot make that bit rate. Bidirectional: use inverted output polarity. */
int      fc_dshot_dma(uint16_t pkt, uint32_t timer_hz, int kbit, uint32_t *arr, uint32_t buf[FC_DSHOT_DMA_LEN]);

/* Bidirectional reply. raw21: the 21 line bits as sampled (the capture code gives these; which
 * end holds the start bit depends on it: VERIFY against the capture implementation).
 * Returns 1 if GCR and CRC are valid; period_us = electrical period, 0 = motor stopped. */
int      fc_dshot_decode_reply(uint32_t raw21, uint32_t *period_us);
uint32_t fc_dshot_encode_reply(uint32_t period_us);
/* Bidirectional reply from input capture: t[] = timer counts of every line edge, starting with
 * the edge that opens the reply; bit_ticks = timer counts per reply bit (the reply runs at 5/4
 * of the DShot rate: 750 kbit/s for DShot600). Rebuilds the 21 line levels for
 * fc_dshot_decode_reply. Returns 1, or 0 if the timing cannot be GCR (a run > 3 bits, > 21 bits). */
int      fc_dshot_edges_to_raw(const uint32_t *t, int n, float bit_ticks, uint32_t *raw21);                  /* ESC side, for tests / HIL */
/* electrical period -> rotor (mechanical) revolutions per second */
float    fc_dshot_rotor_hz(uint32_t period_us, int motor_poles);

#endif
