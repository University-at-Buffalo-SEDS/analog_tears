/* Host tests for the board logic: firing sequence, time sync, SiK check.
 * Built and run by tests/test_firmware_logic.py. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "htfp_logic.h"
#include "rfd_sik.h"
#include "host/fake_sik.h"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static void test_sequence(void)
{
  htfp_seq_t s;
  htfp_seq_init(&s);
  CHECK(htfp_seq_command(&s, 'X', 1, 0) == HTFP_CMD_UNKNOWN);
  CHECK(htfp_seq_command(&s, 'T', 3, 0) == HTFP_CMD_BAD_VALUE);
  CHECK(htfp_seq_command(&s, 'T', 1, 0) == HTFP_CMD_DONE && s.outputs == HTFP_OUT_TANKS);
  CHECK(htfp_seq_command(&s, 'I', 1, 1000) == HTFP_CMD_DONE);
  CHECK(s.state == HTFP_STATE_FIRING && (s.outputs & HTFP_OUT_IGNITER));
  CHECK(htfp_seq_poll(&s, 5999) == 0 && s.state == HTFP_STATE_FIRING);
  CHECK(htfp_seq_poll(&s, 6000) == HTFP_OUT_PILOT && s.state == HTFP_STATE_PILOT_OPEN);
  CHECK(s.outputs & HTFP_OUT_PILOT);
  CHECK(htfp_seq_fire_age(&s, 6000) == 5000);
  CHECK(htfp_seq_poll(&s, 7499) == 0);
  CHECK(htfp_seq_poll(&s, 7500) == HTFP_OUT_PILOT && !(s.outputs & HTFP_OUT_PILOT));
  CHECK(s.state == HTFP_STATE_PILOT_CLOSED);
  CHECK(htfp_seq_poll(&s, 11000) == 0); /* igniter off strictly after 10 s */
  CHECK(htfp_seq_poll(&s, 11001) == HTFP_OUT_IGNITER && s.state == HTFP_STATE_COMPLETE);
  CHECK(s.outputs == HTFP_OUT_TANKS);
  CHECK(htfp_seq_poll(&s, 12000) == 0 && s.state == HTFP_STATE_COMPLETE);
  CHECK(htfp_seq_poll(&s, 13001) == 0 && s.state == HTFP_STATE_IDLE);
  CHECK(htfp_seq_fire_age(&s, 13001) == 0);

  /* Abort during the pilot step: igniter and pilot off, tanks untouched. */
  htfp_seq_command(&s, 'I', 1, 20000);
  htfp_seq_poll(&s, 25000);
  CHECK(s.outputs == (HTFP_OUT_TANKS | HTFP_OUT_IGNITER | HTFP_OUT_PILOT));
  htfp_seq_command(&s, 'I', 2, 25100);
  CHECK(s.state == HTFP_STATE_IDLE && s.outputs == HTFP_OUT_TANKS);
  CHECK(htfp_seq_poll(&s, 40000) == 0);

  /* A "now" read just before the fire (same main-loop pass) is not 5 s later. */
  htfp_seq_init(&s);
  htfp_seq_command(&s, 'I', 1, 100000);
  CHECK(htfp_seq_poll(&s, 99999) == 0 && s.state == HTFP_STATE_FIRING && !(s.outputs & HTFP_OUT_PILOT));
  CHECK(htfp_seq_fire_age(&s, 99999) == 0);
  CHECK(htfp_seq_poll(&s, 104999) == 0 && htfp_seq_poll(&s, 105000) == HTFP_OUT_PILOT);
  CHECK(htfp_seq_poll(&s, 106499) == 0 && htfp_seq_poll(&s, 106500) == HTFP_OUT_PILOT);

  /* Tick wrap-around. */
  htfp_seq_command(&s, 'I', 1, 0xFFFFF000u);
  CHECK(htfp_seq_poll(&s, 0xFFFFF000u + 5000u) == HTFP_OUT_PILOT);
}

static void test_timesync(void)
{
  htfp_timesync_t t;
  int64_t off = 0;
  htfp_timesync_init(&t);
  CHECK(!htfp_timesync_offset(&t, 0, &off));
  const int64_t truth = 1764000000000000LL; /* utc = board + truth */
  const uint32_t delay_us[] = {9000, 4000, 30000, 2500, 12000, 7000};
  uint64_t board = 5000000;
  for (unsigned i = 0; i < 6; ++i, board += 1000000) {
    uint64_t utc_sent = (uint64_t)((int64_t)board + truth);
    htfp_timesync_add(&t, utc_sent, board + delay_us[i]);
  }
  CHECK(htfp_timesync_offset(&t, board, &off));
  CHECK(off == truth - 2500); /* the least-delayed sample wins */
  /* The window forgets old samples. */
  for (unsigned i = 0; i < HTFP_SYNC_WINDOW; ++i, board += 1000000)
    htfp_timesync_add(&t, (uint64_t)((int64_t)board + truth), board + 6000);
  CHECK(htfp_timesync_offset(&t, board, &off) && off == truth - 6000);
  CHECK(!htfp_timesync_offset(&t, board + HTFP_SYNC_STALE_US + 1000000, &off));
  /* A time just before the last sync (a block that began earlier) is fresh. */
  CHECK(htfp_timesync_offset(&t, board - 1500000, &off) && off == truth - 6000);
}

/* ---- the shared fake SiK modem behind rfd_io_t ---- */
/* air_period_ns: the far radio sends a 15-byte frame (a TIME_SYNC) this
 * often, forever, whatever mode the modem is in (0: never). */
typedef struct { fake_sik_t m; uint32_t host_baud; uint64_t now_ns; uint64_t air_period_ns, next_air_ns; } fake_t;
static void fake_write(void *ctx, const uint8_t *d, size_t n)
{
  fake_t *f = ctx;
  for (size_t i = 0; i < n; ++i) fake_sik_from_host(&f->m, f->host_baud, d[i], f->now_ns += 100000u);
}
static int fake_read(void *ctx, uint32_t t)
{
  fake_t *f = ctx;
  const uint64_t until = f->now_ns + (uint64_t)t * 1000000u;
  if (!fake_sik_pending(&f->m) && f->air_period_ns && f->next_air_ns <= until) {
    static const uint8_t frame[15] = {0xA5, 0x5A, 0x82, 0x08, 0x00, 0x96, 0x14, 0x62, 0x06, 0x00, 0x0A, 0xE3, 0x2B, 0x2B, 0x2B};
    if (f->next_air_ns > f->now_ns) f->now_ns = f->next_air_ns;
    f->next_air_ns += f->air_period_ns;
    for (size_t i = 0; i < sizeof frame; ++i) f->m.rx[f->m.rx_tail++ % sizeof f->m.rx] = (char)frame[i];
  }
  if (fake_sik_pending(&f->m)) { f->now_ns += 87000u; return fake_sik_pop(&f->m); } /* a byte at 115200 */
  f->now_ns = until;
  return -1;
}
static void fake_baud(void *ctx, uint32_t b) { ((fake_t *)ctx)->host_baud = b; }
static void fake_delay(void *ctx, uint32_t ms) { ((fake_t *)ctx)->now_ns += (uint64_t)ms * 1000000u; }
static void fake_flush(void *ctx) { fake_t *f = ctx; f->m.rx_head = f->m.rx_tail; }
static uint32_t fake_now_ms(void *ctx) { return (uint32_t)(((fake_t *)ctx)->now_ns / 1000000u); }
static void fake_init(fake_t *f, uint32_t baud, int serial_code, int air, int netid)
{
  fake_sik_init(&f->m, baud, serial_code, air, netid);
  f->host_baud = 0;
  f->now_ns = 0;
  f->air_period_ns = 0;
  f->next_air_ns = 0;
}
#define fp(f, set, name) fake_sik_param(&(f)->m, (f)->m.set, name)

static const rfd_target_t targets[] = {{"SERIAL_SPEED", 115}, {"AIR_SPEED", 250}, {"NETID", 47}, {"ECC", 0},
                                       {"MAVLINK", 0}, {"OPPRESEND", 0}, {"DUTY_CYCLE", 100}, {"LBT_RSSI", 0},
                                       {"RTSCTS", 0}, {"MAX_WINDOW", 131}};
static const uint32_t probes[] = {115200, 57600, 230400};
static const rfd_profile_t profile = {115200, probes, 3, targets, 10, 1100, 1000};

static void test_sik(void)
{
  fake_t f;
  rfd_io_t io = {&f, fake_write, fake_read, fake_baud, fake_delay, fake_flush, fake_now_ms};
  uint32_t found = 0;

  /* Factory modem at 57600: found on the second probe, fixed, moved to 115200. */
  fake_init(&f, 57600, 57, 64, 25);
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_FIXED);
  CHECK(found == 57600 && f.host_baud == 115200 && f.m.modem_baud == 115200);
  CHECK(f.m.saves == 1 && f.m.resets == 1 && !f.m.cmd_mode);
  CHECK(fp(&f, saved, "AIR_SPEED")->value == 250 && fp(&f, saved, "NETID")->value == 47);
  CHECK(fp(&f, saved, "ECC")->value == 0 && fp(&f, saved, "TXPOWER")->value == 30); /* report-only untouched */

  /* Already configured: no writes. */
  int writes = f.m.writes;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_OK);
  CHECK(found == 115200 && f.m.writes == writes && f.m.saves == 1 && !f.m.cmd_mode);

  /* A register the modem refuses: mismatch, nothing saved. */
  fake_init(&f, 115200, 115, 64, 47);
  f.m.reject_reg = 2;
  CHECK(rfd_sik_check(&io, &profile, NULL) == RFD_MISMATCH && f.m.saves == 0 && !f.m.cmd_mode);

  /* Not SiK. */
  fake_init(&f, 115200, 115, 250, 47);
  f.m.banner = "RFD ASYNC 4.03 on RFD900X2";
  CHECK(rfd_sik_check(&io, &profile, NULL) == RFD_NOT_SIK);

  /* Air data from the other radio lands in front of every reply (frame
   * bytes, a NUL included): OK and the parameters are still recognised. */
  static const char noise[] = {(char)0xA5, 0x5A, (char)0x82, 0x00, 0x08, 0x41};
  fake_init(&f, 115200, 115, 64, 47);
  f.m.noise = noise;
  f.m.noise_len = sizeof noise;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_FIXED && found == 115200);
  CHECK(fp(&f, saved, "AIR_SPEED")->value == 250 && !f.m.cmd_mode);
  f.m.noise_len = 0;
  CHECK(rfd_sik_check(&io, &profile, NULL) == RFD_OK);

  /* Nothing answers. */
  fake_init(&f, 9600, 9, 250, 47);
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_NO_MODEM && found == 0 && f.host_baud == 115200);

  /* The UI already running: the other radio sends a frame every 0.9 s, never
   * 1 s of quiet. A modem that answers is still checked and fixed ... */
  fake_init(&f, 115200, 115, 64, 47);
  f.air_period_ns = 900000000u;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_FIXED && found == 115200);
  CHECK(fp(&f, saved, "AIR_SPEED")->value == 250 && !f.m.cmd_mode);

  /* ... and one that does not answer no longer holds boot forever (fw 2.3
   * hung here): the same give-up time as a silent line. */
  fake_init(&f, 9600, 9, 250, 47);
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_NO_MODEM);
  const uint64_t silent_ns = f.now_ns;
  fake_init(&f, 9600, 9, 250, 47);
  f.air_period_ns = 900000000u;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_NO_MODEM && found == 0 && f.host_baud == 115200);
  CHECK(f.now_ns <= silent_ns + 1000000000u);

  /* Air data with no pause at all (a byte every 87 us) cannot hold it either. */
  fake_init(&f, 9600, 9, 250, 47);
  f.air_period_ns = 1300000u;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_NO_MODEM);
  CHECK(f.now_ns <= silent_ns + 1000000000u);
}

int main(void)
{
  test_sequence();
  test_timesync();
  test_sik();
  if (failures) { printf("%d failure(s)\n", failures); return 1; }
  printf("all firmware logic checks passed\n");
  return 0;
}
