#include "rfd_sik.h"

#include <stdbool.h>
#include <string.h>

#define RFD_MAX_PARAMS 32u
#define RFD_NAME_LEN 20u
#define RFD_LINE_LEN 64u
/* After the first reply line, a listing has ended after this much quiet. */
#define RFD_QUIET_MS 150u
/* A whole listing (ATI, ATI5) ends by reply_ms plus this, whatever arrives. */
#define RFD_LISTING_MS 1000u

typedef struct {
  char name[RFD_NAME_LEN];
  uint8_t reg;
  int32_t value;
} rfd_param_t;

static rfd_param_t g_params[RFD_MAX_PARAMS];
static unsigned g_param_count;

static void put_str(const rfd_io_t *io, const char *s)
{
  io->write(io->ctx, (const uint8_t *)s, strlen(s));
}

/* Time left until deadline (0 once it has passed). */
static uint32_t left_ms(const rfd_io_t *io, uint32_t deadline)
{
  const int32_t left = (int32_t)(deadline - io->now_ms(io->ctx));
  return left > 0 ? (uint32_t)left : 0u;
}

/* One line without CR/LF; -1 if nothing completes within quiet_ms of quiet
 * or by the deadline (a part line read by then is returned). */
static int read_line(const rfd_io_t *io, char *buf, size_t cap, uint32_t quiet_ms, uint32_t deadline)
{
  size_t n = 0;
  for (;;) {
    const uint32_t left = left_ms(io, deadline);
    int c = left ? io->read(io->ctx, quiet_ms < left ? quiet_ms : left) : -1;
    if (c < 0) {
      if (n == 0) return -1;
      break;
    }
    if (c == '\r' || c == 0) continue; /* a NUL from air data would end the string */
    if (c == '\n') {
      if (n == 0) continue;
      break;
    }
    if (n + 1 < cap) buf[n++] = (char)c;
  }
  buf[n] = '\0';
  return (int)n;
}

/* Wait up to timeout_ms for a line ending in "OK" (skipping the command
 * echo). Data the other radio sends over the air can land in front of the
 * reply on the same line, so only the end of the line counts; air data that
 * never pauses cannot keep the wait going past timeout_ms. */
static bool expect_ok(const rfd_io_t *io, uint32_t timeout_ms)
{
  char line[RFD_LINE_LEN];
  const uint32_t deadline = io->now_ms(io->ctx) + timeout_ms;
  int n;
  while ((n = read_line(io, line, sizeof line, timeout_ms, deadline)) >= 0)
    if (n >= 2 && strcmp(line + n - 2, "OK") == 0) return true;
  return false;
}

static bool enter_command_mode(const rfd_io_t *io, const rfd_profile_t *p)
{
  io->delay_ms(io->ctx, p->guard_ms);
  io->flush_rx(io->ctx);
  put_str(io, "+++");
  /* SiK answers OK after its own guard time. */
  return expect_ok(io, p->guard_ms + p->reply_ms);
}

static size_t fmt_int(char *out, int32_t v)
{
  char tmp[12];
  size_t n = 0, len = 0;
  uint32_t u = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
  do { tmp[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
  if (v < 0) out[len++] = '-';
  while (n) out[len++] = tmp[--n];
  out[len] = '\0';
  return len;
}

static bool parse_int(const char *s, int32_t *out)
{
  bool neg = false;
  int32_t v = 0;
  if (*s == '-') { neg = true; ++s; }
  if (*s < '0' || *s > '9') return false;
  while (*s >= '0' && *s <= '9') v = v * 10 + (*s++ - '0');
  if (*s) return false;
  *out = neg ? -v : v;
  return true;
}

/* "S3:NETID=25" (air data may precede it on the line) */
static void parse_param(const char *line)
{
  while (*line && !(line[0] == 'S' && line[1] >= '0' && line[1] <= '9')) ++line;
  if (line[0] != 'S' || g_param_count >= RFD_MAX_PARAMS) return;
  const char *p = line + 1;
  unsigned reg = 0;
  if (*p < '0' || *p > '9') return;
  while (*p >= '0' && *p <= '9') reg = reg * 10u + (unsigned)(*p++ - '0');
  if (*p++ != ':') return;
  const char *eq = strchr(p, '=');
  if (!eq || eq == p || (size_t)(eq - p) >= RFD_NAME_LEN || reg > 255u) return;
  rfd_param_t *dst = &g_params[g_param_count];
  if (!parse_int(eq + 1, &dst->value)) return;
  memcpy(dst->name, p, (size_t)(eq - p));
  dst->name[eq - p] = '\0';
  dst->reg = (uint8_t)reg;
  g_param_count++;
}

static void read_params(const rfd_io_t *io, const rfd_profile_t *p)
{
  char line[RFD_LINE_LEN];
  g_param_count = 0;
  io->flush_rx(io->ctx);
  put_str(io, "ATI5\r");
  const uint32_t deadline = io->now_ms(io->ctx) + p->reply_ms + RFD_LISTING_MS;
  uint32_t wait = p->reply_ms;
  while (read_line(io, line, sizeof line, wait, deadline) >= 0) {
    parse_param(line);
    wait = RFD_QUIET_MS;
  }
}

static const rfd_param_t *find_param(const char *name)
{
  for (unsigned i = 0; i < g_param_count; ++i)
    if (strcmp(g_params[i].name, name) == 0) return &g_params[i];
  return NULL;
}

static bool banner_is_sik(const rfd_io_t *io, const rfd_profile_t *p)
{
  char line[RFD_LINE_LEN];
  bool sik = false;
  io->flush_rx(io->ctx);
  put_str(io, "ATI\r");
  const uint32_t deadline = io->now_ms(io->ctx) + p->reply_ms + RFD_LISTING_MS;
  uint32_t wait = p->reply_ms;
  while (read_line(io, line, sizeof line, wait, deadline) >= 0) {
    if (strstr(line, "SiK")) sik = true;
    wait = RFD_QUIET_MS;
  }
  return sik;
}

static bool all_targets_match(const rfd_profile_t *p)
{
  for (unsigned i = 0; i < p->target_count; ++i) {
    const rfd_param_t *have = find_param(p->targets[i].name);
    if (have && have->value != p->targets[i].value) return false;
  }
  return g_param_count > 0;
}

static void leave(const rfd_io_t *io, const rfd_profile_t *p)
{
  put_str(io, "ATO\r");
  (void)expect_ok(io, p->reply_ms);
}

rfd_result_t rfd_sik_check(const rfd_io_t *io, const rfd_profile_t *p, uint32_t *found_baud)
{
  uint32_t baud = 0;
  for (unsigned i = 0; i < p->probe_count && !baud; ++i) {
    io->set_baud(io->ctx, p->probe_bauds[i]);
    if (enter_command_mode(io, p)) baud = p->probe_bauds[i];
  }
  if (found_baud) *found_baud = baud;
  if (!baud) {
    io->set_baud(io->ctx, p->baud);
    return RFD_NO_MODEM;
  }
  if (!banner_is_sik(io, p)) {
    leave(io, p);
    io->set_baud(io->ctx, p->baud);
    return RFD_NOT_SIK;
  }
  read_params(io, p);
  if (g_param_count == 0) {
    leave(io, p);
    io->set_baud(io->ctx, p->baud);
    return RFD_MISMATCH;
  }

  bool changed = false, failed = false;
  for (unsigned i = 0; i < p->target_count; ++i) {
    const rfd_param_t *have = find_param(p->targets[i].name);
    if (!have || have->value == p->targets[i].value) continue; /* absent names are skipped */
    char cmd[24] = "ATS";
    size_t n = 3 + fmt_int(cmd + 3, have->reg);
    cmd[n++] = '=';
    n += fmt_int(cmd + n, p->targets[i].value);
    cmd[n++] = '\r';
    cmd[n] = '\0';
    io->flush_rx(io->ctx);
    put_str(io, cmd);
    if (expect_ok(io, p->reply_ms)) changed = true;
    else failed = true;
  }
  if (failed || !changed) {
    leave(io, p);
    io->set_baud(io->ctx, p->baud);
    return failed ? RFD_MISMATCH : (baud == p->baud ? RFD_OK : RFD_MISMATCH);
  }

  io->flush_rx(io->ctx);
  put_str(io, "AT&W\r");
  if (!expect_ok(io, p->reply_ms)) {
    leave(io, p);
    io->set_baud(io->ctx, p->baud);
    return RFD_MISMATCH;
  }
  put_str(io, "ATZ\r"); /* restarts at the new settings; no reply */
  io->set_baud(io->ctx, p->baud);
  io->delay_ms(io->ctx, 1500u);
  if (!enter_command_mode(io, p)) return RFD_MISMATCH;
  read_params(io, p);
  const bool ok = all_targets_match(p);
  leave(io, p);
  return ok ? RFD_FIXED : RFD_MISMATCH;
}
