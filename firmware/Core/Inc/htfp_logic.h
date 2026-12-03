/* HTFP board logic with no HAL dependency (host-tested in tests/):
 * the one-way time-sync estimator and the firing sequence. */
#ifndef HTFP_LOGIC_H
#define HTFP_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- time sync (docs/link-protocol.md "Board time and time sync") ---- */
#define HTFP_SYNC_WINDOW 16u
/* An estimate older than this is reported as not valid (the board clock
 * drifts ~50 ppm, i.e. 3 ms a minute). */
#define HTFP_SYNC_STALE_US (120ull * 1000000ull)

typedef struct {
  int64_t sample[HTFP_SYNC_WINDOW];
  uint8_t count;
  uint8_t next;
  uint64_t last_rx_us;
  uint32_t received;
} htfp_timesync_t;

void htfp_timesync_init(htfp_timesync_t *t);
/* A TIME_SYNC carrying utc_us arrived at board time rx_us. */
void htfp_timesync_add(htfp_timesync_t *t, uint64_t utc_us, uint64_t rx_us);
/* Best offset (utc = board_us + offset): the largest sample in the window,
 * i.e. the one that saw the least radio delay. False if none is fresh. */
bool htfp_timesync_offset(const htfp_timesync_t *t, uint64_t now_us, int64_t *offset_us);

/* ---- outputs and the firing sequence ---- */
#define HTFP_OUT_IGNITER 0x01u
#define HTFP_OUT_PILOT 0x02u
#define HTFP_OUT_TANKS 0x04u
#define HTFP_OUT_SPARE 0x08u

#define HTFP_PILOT_DELAY_MS 5000u    /* igniter on -> pilot valve open */
#define HTFP_PILOT_ON_MS 1500u       /* pilot valve open time */
#define HTFP_IGNITER_OFF_MS 10000u   /* igniter on -> igniter off */
#define HTFP_COMPLETE_HOLD_MS 2000u  /* "complete" stays visible this long */

typedef enum {
  HTFP_STATE_IDLE = 0,
  HTFP_STATE_FIRING = 1,
  HTFP_STATE_PILOT_OPEN = 2,
  HTFP_STATE_PILOT_CLOSED = 3,
  HTFP_STATE_COMPLETE = 4,
} htfp_state_t;

typedef enum { HTFP_CMD_DONE = 0, HTFP_CMD_UNKNOWN = 1, HTFP_CMD_BAD_VALUE = 2 } htfp_cmd_result_t;

typedef struct {
  htfp_state_t state;
  uint8_t outputs;     /* wanted output levels, HTFP_OUT_* */
  uint32_t fire_ms;    /* when the igniter was fired */
  uint32_t step_ms;    /* when the current step began */
} htfp_seq_t;

void htfp_seq_init(htfp_seq_t *s);
/* cmd 'I','P','T','S'; value 1 on, 2 off. Updates s->outputs. */
htfp_cmd_result_t htfp_seq_command(htfp_seq_t *s, uint8_t cmd, uint8_t value, uint32_t now_ms);
/* Advance the sequence. Returns the HTFP_OUT_* bits the sequence itself
 * changed (for the unsolicited ACKs), 0 if none. */
uint8_t htfp_seq_poll(htfp_seq_t *s, uint32_t now_ms);
/* ms since the igniter was fired, 0 when idle. */
uint32_t htfp_seq_fire_age(const htfp_seq_t *s, uint32_t now_ms);
uint8_t htfp_out_bit(uint8_t cmd);

#ifdef __cplusplus
}
#endif
#endif
