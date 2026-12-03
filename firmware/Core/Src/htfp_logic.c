#include "htfp_logic.h"

#include <string.h>

void htfp_timesync_init(htfp_timesync_t *t)
{
  memset(t, 0, sizeof(*t));
}

void htfp_timesync_add(htfp_timesync_t *t, uint64_t utc_us, uint64_t rx_us)
{
  t->sample[t->next] = (int64_t)utc_us - (int64_t)rx_us;
  t->next = (uint8_t)((t->next + 1u) % HTFP_SYNC_WINDOW);
  if (t->count < HTFP_SYNC_WINDOW) t->count++;
  t->last_rx_us = rx_us;
  t->received++;
}

bool htfp_timesync_offset(const htfp_timesync_t *t, uint64_t now_us, int64_t *offset_us)
{
  if (t->count == 0) return false;
  /* now_us may precede the last sync (a block that began before it). */
  if (now_us > t->last_rx_us && now_us - t->last_rx_us > HTFP_SYNC_STALE_US) return false;
  int64_t best = t->sample[0];
  for (uint8_t i = 1; i < t->count; ++i)
    if (t->sample[i] > best) best = t->sample[i];
  *offset_us = best;
  return true;
}

/* Signed elapsed ms: a "now" read before the step began counts as not yet
 * (an unsigned difference would wrap to ~49 days and fire the next step). */
static inline int32_t elapsed(uint32_t now_ms, uint32_t since_ms) { return (int32_t)(now_ms - since_ms); }

void htfp_seq_init(htfp_seq_t *s)
{
  memset(s, 0, sizeof(*s));
  s->state = HTFP_STATE_IDLE;
}

uint8_t htfp_out_bit(uint8_t cmd)
{
  switch (cmd) {
  case 'I': return HTFP_OUT_IGNITER;
  case 'P': return HTFP_OUT_PILOT;
  case 'T': return HTFP_OUT_TANKS;
  case 'S': return HTFP_OUT_SPARE;
  default: return 0;
  }
}

htfp_cmd_result_t htfp_seq_command(htfp_seq_t *s, uint8_t cmd, uint8_t value, uint32_t now_ms)
{
  const uint8_t bit = htfp_out_bit(cmd);
  if (!bit) return HTFP_CMD_UNKNOWN;
  if (value != 1u && value != 2u) return HTFP_CMD_BAD_VALUE;
  const bool on = value == 1u;
  if (cmd == 'I') {
    if (on) {
      /* Fire (or restart) the sequence. */
      s->outputs |= HTFP_OUT_IGNITER;
      s->state = HTFP_STATE_FIRING;
      s->fire_ms = now_ms;
      s->step_ms = now_ms;
    } else {
      /* Abort: igniter and pilot off. */
      s->outputs &= (uint8_t)~(HTFP_OUT_IGNITER | HTFP_OUT_PILOT);
      s->state = HTFP_STATE_IDLE;
    }
    return HTFP_CMD_DONE;
  }
  if (on) s->outputs |= bit;
  else s->outputs &= (uint8_t)~bit;
  return HTFP_CMD_DONE;
}

uint8_t htfp_seq_poll(htfp_seq_t *s, uint32_t now_ms)
{
  switch (s->state) {
  case HTFP_STATE_FIRING:
    if (elapsed(now_ms, s->fire_ms) >= (int32_t)HTFP_PILOT_DELAY_MS) {
      s->outputs |= HTFP_OUT_PILOT;
      s->state = HTFP_STATE_PILOT_OPEN;
      s->step_ms = now_ms;
      return HTFP_OUT_PILOT;
    }
    break;
  case HTFP_STATE_PILOT_OPEN:
    if (elapsed(now_ms, s->step_ms) >= (int32_t)HTFP_PILOT_ON_MS) {
      s->outputs &= (uint8_t)~HTFP_OUT_PILOT;
      s->state = HTFP_STATE_PILOT_CLOSED;
      s->step_ms = now_ms;
      return HTFP_OUT_PILOT;
    }
    break;
  case HTFP_STATE_PILOT_CLOSED:
    if (elapsed(now_ms, s->fire_ms) > (int32_t)HTFP_IGNITER_OFF_MS) {
      s->outputs &= (uint8_t)~HTFP_OUT_IGNITER;
      s->state = HTFP_STATE_COMPLETE;
      s->step_ms = now_ms;
      return HTFP_OUT_IGNITER;
    }
    break;
  case HTFP_STATE_COMPLETE:
    if (elapsed(now_ms, s->step_ms) >= (int32_t)HTFP_COMPLETE_HOLD_MS) s->state = HTFP_STATE_IDLE;
    break;
  case HTFP_STATE_IDLE:
  default:
    break;
  }
  return 0;
}

uint32_t htfp_seq_fire_age(const htfp_seq_t *s, uint32_t now_ms)
{
  if (s->state == HTFP_STATE_IDLE || elapsed(now_ms, s->fire_ms) < 0) return 0u;
  return now_ms - s->fire_ms;
}
