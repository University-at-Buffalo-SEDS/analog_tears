/* A scripted RFD900 SiK modem for host tests (header-only).
 * Command mode follows SiK: "+++" -> OK, AT commands echoed, ATI banner,
 * ATI5 "S<n>:<NAME>=<value>" lines, ATSn=v, AT&W, ATZ (restart at the saved
 * serial speed), ATO. In data mode, bytes go to data_out (the far end). */
#ifndef FAKE_SIK_H
#define FAKE_SIK_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct { const char *name; int reg; int value; } fake_sik_param_t;

typedef struct {
  uint32_t modem_baud;
  int cmd_mode, plus;
  char line[64];
  size_t line_len;
  char rx[16384]; /* modem -> host */
  size_t rx_head, rx_tail;
  fake_sik_param_t live[16], saved[16];
  int nparams;
  const char *banner;
  int reject_reg; /* ATS to this register answers ERROR */
  int writes, saves, resets;
  void (*data_out)(void *ctx, uint8_t byte);
  void *data_ctx;
  uint64_t last_byte_ns; /* for the +++ guard time */
  int guard_ok;
  /* Bytes received over the air while in command mode (another radio
   * streaming at us): put in front of every reply, as on the bench. */
  const char *noise;
  size_t noise_len;
} fake_sik_t;

#define FAKE_SIK_GUARD_NS 1000000000ull

static inline uint32_t fake_sik_speed_baud(int code)
{
  static const int map[][2] = {{9, 9600}, {19, 19200}, {38, 38400}, {57, 57600}, {115, 115200}, {230, 230400}};
  for (unsigned i = 0; i < sizeof map / sizeof map[0]; ++i)
    if (map[i][0] == code) return (uint32_t)map[i][1];
  return 0;
}

static inline void fake_sik_say(fake_sik_t *f, const char *s)
{
  for (size_t i = 0; i < f->noise_len; ++i) f->rx[f->rx_tail++ % sizeof f->rx] = f->noise[i];
  while (*s) f->rx[f->rx_tail++ % sizeof f->rx] = *s++;
}

static inline fake_sik_param_t *fake_sik_param(fake_sik_t *f, fake_sik_param_t *set, const char *name)
{
  for (int i = 0; i < f->nparams; ++i)
    if (!strcmp(set[i].name, name)) return &set[i];
  return NULL;
}

static inline void fake_sik_line(fake_sik_t *f, const char *cmd)
{
  fake_sik_say(f, cmd);
  fake_sik_say(f, "\r\n");
  if (!strcmp(cmd, "ATI")) {
    fake_sik_say(f, f->banner);
    fake_sik_say(f, "\r\n");
  } else if (!strcmp(cmd, "ATI5")) {
    for (int i = 0; i < f->nparams; ++i) {
      char l[64];
      snprintf(l, sizeof l, "S%d:%s=%d\r\n", f->live[i].reg, f->live[i].name, f->live[i].value);
      fake_sik_say(f, l);
    }
  } else if (!strncmp(cmd, "ATS", 3)) {
    int reg, v;
    if (sscanf(cmd + 3, "%d=%d", &reg, &v) == 2 && reg != f->reject_reg) {
      for (int i = 0; i < f->nparams; ++i)
        if (f->live[i].reg == reg) f->live[i].value = v;
      f->writes++;
      fake_sik_say(f, "OK\r\n");
    } else {
      fake_sik_say(f, "ERROR\r\n");
    }
  } else if (!strcmp(cmd, "AT&W")) {
    memcpy(f->saved, f->live, sizeof f->live);
    f->saves++;
    fake_sik_say(f, "OK\r\n");
  } else if (!strcmp(cmd, "ATZ")) {
    f->resets++;
    f->cmd_mode = 0;
    memcpy(f->live, f->saved, sizeof f->live);
    f->modem_baud = fake_sik_speed_baud(fake_sik_param(f, f->saved, "SERIAL_SPEED")->value);
  } else if (!strcmp(cmd, "ATO")) {
    fake_sik_say(f, "OK\r\n");
    f->cmd_mode = 0;
  } else {
    fake_sik_say(f, "ERROR\r\n");
  }
}

/* A byte from the host at host_baud and time now_ns (garbage if the bauds
 * differ). In data mode every byte goes to the far end; "+++" enters command
 * mode only when the first '+' follows a guard time of silence, as SiK does. */
static inline void fake_sik_from_host(fake_sik_t *f, uint32_t host_baud, uint8_t c, uint64_t now_ns)
{
  const int quiet = !f->last_byte_ns || now_ns - f->last_byte_ns >= FAKE_SIK_GUARD_NS;
  f->last_byte_ns = now_ns ? now_ns : 1;
  if (host_baud != f->modem_baud) return;
  if (!f->cmd_mode) {
    if (c == '+' && (f->plus > 0 || quiet)) f->plus++;
    else f->plus = 0;
    if (f->plus == 3) {
      f->cmd_mode = 1;
      f->plus = 0;
      f->line_len = 0;
      fake_sik_say(f, "OK\r\n");
      return;
    }
    if (f->data_out) f->data_out(f->data_ctx, c);
    return;
  }
  if (c == '\r') {
    f->line[f->line_len] = 0;
    f->line_len = 0;
    fake_sik_line(f, f->line);
  } else if (f->line_len + 1 < sizeof f->line) {
    f->line[f->line_len++] = (char)c;
  }
}

static inline int fake_sik_pending(const fake_sik_t *f) { return f->rx_head != f->rx_tail; }
static inline uint8_t fake_sik_pop(fake_sik_t *f) { return (uint8_t)f->rx[f->rx_head++ % sizeof f->rx]; }

static inline void fake_sik_init(fake_sik_t *f, uint32_t baud, int serial_code, int air, int netid)
{
  memset(f, 0, sizeof *f);
  f->modem_baud = baud;
  f->banner = "RFD SiK 3.53 on RFD900x";
  f->reject_reg = -1;
  const fake_sik_param_t p[] = {{"FORMAT", 0, 25}, {"SERIAL_SPEED", 1, serial_code}, {"AIR_SPEED", 2, air},
                                {"NETID", 3, netid}, {"TXPOWER", 4, 30}, {"ECC", 5, 1}, {"MAVLINK", 6, 1},
                                {"MIN_FREQ", 8, 902000}, {"MAX_FREQ", 9, 928000}, {"NUM_CHANNELS", 10, 50},
                                {"DUTY_CYCLE", 11, 100}, {"LBT_RSSI", 12, 0}, {"RTSCTS", 14, 0},
                                {"MAX_WINDOW", 15, 131}};
  f->nparams = (int)(sizeof p / sizeof p[0]);
  memcpy(f->live, p, sizeof p);
  memcpy(f->saved, p, sizeof p);
}

#endif
