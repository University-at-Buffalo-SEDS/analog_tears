/* Host tests for the board logic: firing sequence, time sync, SiK check.
 * Built and run by tests/test_firmware_logic.py. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "htfp_logic.h"
#include "rfd_sik.h"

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
}

/* ---- fake SiK modem ---- */
typedef struct { const char *name; int reg; int value; } fparam_t;
typedef struct {
  uint32_t modem_baud, host_baud;
  int cmd_mode, plus;
  char line[64]; size_t line_len;
  char rx[8192]; size_t rx_head, rx_tail;
  fparam_t live[16], saved[16]; int nparams;
  const char *banner;
  int reject_reg; /* ATS to this register answers ERROR */
  int writes, saves, resets;
} fake_t;

static const int sik_speeds[][2] = {{57, 57600}, {115, 115200}, {230, 230400}, {9, 9600}, {19, 19200}, {38, 38400}};
static uint32_t speed_baud(int code) {
  for (unsigned i = 0; i < sizeof sik_speeds / sizeof sik_speeds[0]; ++i) if (sik_speeds[i][0] == code) return (uint32_t)sik_speeds[i][1];
  return 0;
}
static void say(fake_t *f, const char *s) { while (*s) f->rx[f->rx_tail++ % sizeof f->rx] = *s++; }
static fparam_t *fp(fake_t *f, fparam_t *set, const char *name) {
  for (int i = 0; i < f->nparams; ++i) if (!strcmp(set[i].name, name)) return &set[i];
  return NULL;
}
static void fake_line(fake_t *f, const char *cmd)
{
  say(f, cmd); say(f, "\r\n"); /* echo */
  if (!strcmp(cmd, "ATI")) { say(f, f->banner); say(f, "\r\n"); }
  else if (!strcmp(cmd, "ATI5")) {
    for (int i = 0; i < f->nparams; ++i) {
      char l[64]; snprintf(l, sizeof l, "S%d:%s=%d\r\n", f->live[i].reg, f->live[i].name, f->live[i].value); say(f, l);
    }
  } else if (!strncmp(cmd, "ATS", 3)) {
    int reg, v;
    if (sscanf(cmd + 3, "%d=%d", &reg, &v) == 2 && reg != f->reject_reg) {
      for (int i = 0; i < f->nparams; ++i) if (f->live[i].reg == reg) f->live[i].value = v;
      f->writes++; say(f, "OK\r\n");
    } else say(f, "ERROR\r\n");
  } else if (!strcmp(cmd, "AT&W")) { memcpy(f->saved, f->live, sizeof f->live); f->saves++; say(f, "OK\r\n"); }
  else if (!strcmp(cmd, "ATZ")) {
    f->resets++; f->cmd_mode = 0; memcpy(f->live, f->saved, sizeof f->live);
    f->modem_baud = speed_baud(fp(f, f->saved, "SERIAL_SPEED")->value);
  } else if (!strcmp(cmd, "ATO")) { say(f, "OK\r\n"); f->cmd_mode = 0; }
  else say(f, "ERROR\r\n");
}
static void fake_write(void *ctx, const uint8_t *d, size_t n)
{
  fake_t *f = ctx;
  if (f->host_baud != f->modem_baud) return; /* garbage at the wrong baud */
  for (size_t i = 0; i < n; ++i) {
    char c = (char)d[i];
    if (!f->cmd_mode) {
      f->plus = c == '+' ? f->plus + 1 : 0;
      if (f->plus == 3) { f->cmd_mode = 1; f->plus = 0; f->line_len = 0; say(f, "OK\r\n"); }
      continue;
    }
    if (c == '\r') { f->line[f->line_len] = 0; f->line_len = 0; fake_line(f, f->line); }
    else if (f->line_len + 1 < sizeof f->line) f->line[f->line_len++] = c;
  }
}
static int fake_read(void *ctx, uint32_t t) { fake_t *f = ctx; (void)t; return f->rx_head == f->rx_tail ? -1 : (unsigned char)f->rx[f->rx_head++ % sizeof f->rx]; }
static void fake_baud(void *ctx, uint32_t b) { ((fake_t *)ctx)->host_baud = b; }
static void fake_delay(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }
static void fake_flush(void *ctx) { fake_t *f = ctx; f->rx_head = f->rx_tail; }

static void fake_init(fake_t *f, uint32_t baud, int serial_code, int air, int netid)
{
  memset(f, 0, sizeof *f);
  f->modem_baud = baud;
  f->banner = "RFD SiK 3.53 on RFD900x";
  f->reject_reg = -1;
  const fparam_t p[] = {{"FORMAT", 0, 25}, {"SERIAL_SPEED", 1, serial_code}, {"AIR_SPEED", 2, air}, {"NETID", 3, netid},
                        {"TXPOWER", 4, 30}, {"ECC", 5, 1}, {"MAVLINK", 6, 1}, {"MIN_FREQ", 8, 902000},
                        {"MAX_FREQ", 9, 928000}, {"NUM_CHANNELS", 10, 50}, {"DUTY_CYCLE", 11, 100},
                        {"LBT_RSSI", 12, 0}, {"RTSCTS", 14, 0}, {"MAX_WINDOW", 15, 131}};
  f->nparams = (int)(sizeof p / sizeof p[0]);
  memcpy(f->live, p, sizeof p);
  memcpy(f->saved, p, sizeof p);
}

static const rfd_target_t targets[] = {{"SERIAL_SPEED", 115}, {"AIR_SPEED", 250}, {"NETID", 47}, {"ECC", 0},
                                       {"MAVLINK", 0}, {"OPPRESEND", 0}, {"DUTY_CYCLE", 100}, {"LBT_RSSI", 0},
                                       {"RTSCTS", 0}, {"MAX_WINDOW", 131}};
static const uint32_t probes[] = {115200, 57600, 230400};
static const rfd_profile_t profile = {115200, probes, 3, targets, 10, 1100, 1000};

static void test_sik(void)
{
  fake_t f;
  rfd_io_t io = {&f, fake_write, fake_read, fake_baud, fake_delay, fake_flush};
  uint32_t found = 0;

  /* Factory modem at 57600: found on the second probe, fixed, moved to 115200. */
  fake_init(&f, 57600, 57, 64, 25);
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_FIXED);
  CHECK(found == 57600 && f.host_baud == 115200 && f.modem_baud == 115200);
  CHECK(f.saves == 1 && f.resets == 1 && !f.cmd_mode);
  CHECK(fp(&f, f.saved, "AIR_SPEED")->value == 250 && fp(&f, f.saved, "NETID")->value == 47);
  CHECK(fp(&f, f.saved, "ECC")->value == 0 && fp(&f, f.saved, "TXPOWER")->value == 30); /* report-only untouched */

  /* Already configured: no writes. */
  int writes = f.writes;
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_OK);
  CHECK(found == 115200 && f.writes == writes && f.saves == 1 && !f.cmd_mode);

  /* A register the modem refuses: mismatch, nothing saved. */
  fake_init(&f, 115200, 115, 64, 47);
  f.reject_reg = 2;
  CHECK(rfd_sik_check(&io, &profile, NULL) == RFD_MISMATCH && f.saves == 0 && !f.cmd_mode);

  /* Not SiK. */
  fake_init(&f, 115200, 115, 250, 47);
  f.banner = "RFD ASYNC 4.03 on RFD900X2";
  CHECK(rfd_sik_check(&io, &profile, NULL) == RFD_NOT_SIK);

  /* Nothing answers. */
  fake_init(&f, 9600, 9, 250, 47);
  CHECK(rfd_sik_check(&io, &profile, &found) == RFD_NO_MODEM && found == 0 && f.host_baud == 115200);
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
