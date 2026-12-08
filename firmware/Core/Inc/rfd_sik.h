/* RFD900 SiK modem check against config/rfd-profile.json (see
 * docs/link-protocol.md "Radio profile"). No HAL dependency: the board passes
 * its UART through rfd_io_t, the host tests pass a scripted fake modem. */
#ifndef RFD_SIK_H
#define RFD_SIK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  RFD_NOT_RUN = 0,
  RFD_OK = 1,       /* already matched the profile */
  RFD_FIXED = 2,    /* written, restarted and verified */
  RFD_NO_MODEM = 3, /* no OK to +++ at any probe baud */
  RFD_NOT_SIK = 4,  /* ATI banner is not SiK */
  RFD_MISMATCH = 5, /* a write or the verify failed */
} rfd_result_t;

typedef struct {
  void *ctx;
  void (*write)(void *ctx, const uint8_t *data, size_t len);
  int (*read)(void *ctx, uint32_t timeout_ms); /* a byte, or -1 on timeout */
  void (*set_baud)(void *ctx, uint32_t baud);
  void (*delay_ms)(void *ctx, uint32_t ms);
  void (*flush_rx)(void *ctx);
  /* Milliseconds, any origin (wraps). Every wait in the check ends by a hard
   * deadline on this clock, not only after quiet: the other radio sending
   * steadily (the UI's TIME_SYNC once a second) must not hold up boot. */
  uint32_t (*now_ms)(void *ctx);
} rfd_io_t;

typedef struct {
  const char *name;
  int32_t value;
} rfd_target_t;

typedef struct {
  uint32_t baud;               /* serial speed the modem must end up at */
  const uint32_t *probe_bauds; /* tried in order; the first should be baud */
  unsigned probe_count;
  const rfd_target_t *targets;
  unsigned target_count;
  uint32_t guard_ms;
  uint32_t reply_ms;
} rfd_profile_t;

/* Runs the whole check. Leaves the UART at profile->baud and the modem in
 * data mode. found_baud (optional) receives the baud the modem answered at. */
rfd_result_t rfd_sik_check(const rfd_io_t *io, const rfd_profile_t *profile, uint32_t *found_baud);

#ifdef __cplusplus
}
#endif
#endif
