/* Whole-board host simulation of the HTFP firmware (no Renode): the real
 * htfp_app.c, htfp_board.c, ad7193.c, codec, logic and SiK check run against
 * modelled hardware in simulated time:
 *   - an AD7193 at the SPI byte level (comm register state machine,
 *     continuous read, single conversions, the temperature sensor, reset,
 *     conversion timing from FS, DOUT/RDY falling edges into EXTI);
 *   - ADC1 scan DMA (pressure, die temperature, VREFINT) and ADC2 (battery);
 *   - USART1 RX interrupts and DMA1 channel 4 TX, paced at the baud rate;
 *   - an RFD900 SiK modem (fake_sik.h) that starts at 57600 with factory
 *     settings, and the UI on the far side of the radio link.
 * Run with "deaf", the radio passes data but never answers +++.
 * A scenario drives commands, time sync, CONFIG, garbage and an AD7193 stall.
 * Output (stdout, JSON) is checked by tests/test_board_sim.py with the UI's
 * own decoder. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ad7193.h"
#include "host/fake_sik.h"
#include "htfp_app.h"
#include "htfp_board.h"
#include "htfp_codec.h"
#include "main.h"

/* Strict -std=c11 on glibc does not define M_PI (it is POSIX, not C). */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---------------------------------------------------------------- stub state */
uint32_t SystemCoreClock = 72000000u;
CoreDebug_Type host_coredebug;
DWT_Type host_dwt;
uint32_t host_primask;
GPIO_TypeDef host_gpio[3] = {{0}, {1}, {2}};
USART_TypeDef host_usart1;
DMA_TypeDef host_dma1;
DMA_Channel_TypeDef host_dma1_ch4;

ADC_HandleTypeDef hadc1 = {1, {0, DISABLE, 1}};
ADC_HandleTypeDef hadc2 = {2, {0, DISABLE, 1}};
SPI_HandleTypeDef hspi1 = {1};
UART_HandleTypeDef huart1 = {&host_usart1, {57600}};

void Error_Handler(void) { fprintf(stderr, "Error_Handler\n"); abort(); }
void DMA1_Channel4_IRQHandler(void);

/* ---------------------------------------------------------------- time */
static uint64_t g_ns;          /* simulated time */
static int g_in_isr;
static void advance_to(uint64_t target_ns);
static double now_s(void) { return (double)g_ns / 1e9; }

uint32_t HAL_GetTick(void)
{
  advance_to(g_ns + 1000u); /* every look at the clock costs 1 µs */
  return (uint32_t)(g_ns / 1000000u);
}
void HAL_Delay(uint32_t ms) { advance_to(g_ns + (uint64_t)ms * 1000000u); }

/* ---------------------------------------------------------------- NVIC/EXTI */
static int g_exti_enabled, g_exti_pending, g_dma4_pending;
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t pre, uint32_t sub) { (void)irq; (void)pre; (void)sub; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { if (irq == EXTI15_10_IRQn) g_exti_enabled = 1; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { if (irq == EXTI15_10_IRQn) g_exti_enabled = 0; }
void host_exti_clear(uint16_t pin) { if (pin == DATA_READY_Pin) g_exti_pending = 0; }

/* ---------------------------------------------------------------- GPIO log */
static uint8_t g_pins[3][16];
static char g_gpio_buf[1 << 16];
static size_t g_gpio_len;

static int pin_index(uint16_t pin) { int i = 0; while (pin > 1u) { pin >>= 1; ++i; } return i; }

static int ad_rdy_low(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s)
{
  const int i = pin_index(pin);
  if (g_pins[port->port][i] != (uint8_t)s && port == GPIOB)
    g_gpio_len += (size_t)snprintf(g_gpio_buf + g_gpio_len, sizeof g_gpio_buf - g_gpio_len,
                                   "%s[%.6f,%d,%d]", g_gpio_len ? "," : "", now_s(), i, (int)s);
  g_pins[port->port][i] = (uint8_t)s;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if (port == DATA_READY_GPIO_Port && pin == DATA_READY_Pin) return ad_rdy_low() ? GPIO_PIN_RESET : GPIO_PIN_SET;
  return g_pins[port->port][pin_index(pin)] ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/* ---------------------------------------------------------------- ADCs */
static volatile uint16_t *g_adc1_dma;
static uint32_t g_adc1_len;
static int g_adc1_scan_ok;
static uint32_t g_adc1_rank_channel[4];
static uint32_t g_adc1_rank_time[4];
#define RAW_TEMP_30C 1748u
#define RAW_VREF_3V3 1489u
#define RAW_BATTERY 1577u

static uint16_t pressure_at(double t) { return (uint16_t)(1500 + ((int)(t * 20.0) % 7) * 37); } /* steps every 50 ms */

HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c)
{
  if (h->instance == 1 && c->Rank >= 1u && c->Rank <= 3u) {
    g_adc1_rank_channel[c->Rank] = c->Channel;
    g_adc1_rank_time[c->Rank] = c->SamplingTime;
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *data, uint32_t len)
{
  if (h->instance != 1) return HAL_ERROR;
  g_adc1_dma = (volatile uint16_t *)data;
  g_adc1_len = len;
  g_adc1_scan_ok = h->Init.ScanConvMode == ADC_SCAN_ENABLE && h->Init.NbrOfConversion == 3u && len == 3u &&
                   g_adc1_rank_channel[1] == ADC_CHANNEL_0 && g_adc1_rank_channel[2] == ADC_CHANNEL_TEMPSENSOR &&
                   g_adc1_rank_channel[3] == ADC_CHANNEL_VREFINT &&
                   g_adc1_rank_time[2] == ADC_SAMPLETIME_239CYCLES_5 &&
                   g_adc1_rank_time[3] == ADC_SAMPLETIME_239CYCLES_5;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *h) { (void)h; g_adc1_dma = NULL; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t t) { (void)h; (void)t; return HAL_OK; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) { return h->instance == 2 ? RAW_BATTERY : 0u; }
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }

static void adc1_update(void)
{
  if (!g_adc1_dma || !g_adc1_scan_ok) {
    if (g_adc1_dma) g_adc1_dma[0] = pressure_at(now_s());
    return;
  }
  g_adc1_dma[0] = pressure_at(now_s());
  g_adc1_dma[1] = RAW_TEMP_30C;
  g_adc1_dma[2] = RAW_VREF_3V3;
}

/* ---------------------------------------------------------------- AD7193 model */
#define AD_MCLK 4915200.0
#define AD_TEMP_C 31.0
typedef struct {
  uint32_t mode, config;
  int cread;
  int phase; /* 0 comm, 1 writing, 2 reading */
  int wreg, wleft;
  uint32_t wval;
  uint8_t q[5];
  int qn, qpos;
  int ff;
  int running;          /* converting */
  int next_ch;          /* next channel in the sequence */
  uint64_t next_conv_ns;
  int have_data;        /* unread conversion (RDY low) */
  uint32_t data;
  uint8_t status;
  uint64_t conv_ns;
  int read_is_exit;
  uint64_t stall_from_ns, stall_to_ns;
  /* Every result railed with ERR (reference lost, e.g. a loose cable on the
   * bench): load cells and the temperature sensor alike. */
  uint64_t rail_from_ns, rail_to_ns;
  unsigned resets;
} ad_t;
static ad_t ad;

static char g_conv_buf[1 << 22];
static size_t g_conv_len;
static unsigned g_temp_reads, g_discarded_reads;

static int ad_rdy_low(void) { return ad.have_data; }

static uint32_t ad_fs(void) { uint32_t fs = ad.mode & 0x3FFu; return fs ? fs : 1u; }
static int ad_md(void) { return (int)((ad.mode >> 21) & 7u); }
static uint64_t ad_settle_ns(void) { return (uint64_t)(4.0 * 1024.0 * ad_fs() / AD_MCLK * 1e9); }

static uint32_t clamp24(double v) { return v < 0 ? 0u : (v > 16777215.0 ? 16777215u : (uint32_t)v); }
static uint32_t code_for(int ch, double t)
{
  const double noise = (double)((int)(rand() % 101) - 50);
  if (ch == 0) return clamp24(8388608.0 + 30000.0 * sin(2 * M_PI * 3.0 * t) + noise);
  return clamp24(8388608.0 - 200000.0 + 5000.0 * t + noise);
}

static int channel_enabled(int ch) { return (int)((ad.config >> (8 + ch)) & 1u); }

static void ad_restart_conversions(void)
{
  ad.have_data = 0;
  const int md = ad_md();
  ad.running = (md == 0 || md == 1);
  ad.next_ch = channel_enabled(0) ? 0 : 1;
  ad.next_conv_ns = g_ns + ad_settle_ns();
}

static void ad_reset(void)
{
  const uint64_t from = ad.stall_from_ns, to = ad.stall_to_ns;
  const uint64_t rfrom = ad.rail_from_ns, rto = ad.rail_to_ns;
  const unsigned resets = ad.resets;
  memset(&ad, 0, sizeof ad);
  ad.stall_from_ns = from;
  ad.stall_to_ns = to;
  ad.rail_from_ns = rfrom;
  ad.rail_to_ns = rto;
  ad.resets = resets;
  ad.mode = 0x080060u;
  ad.config = 0x000117u;
  ad.resets++;
  ad_restart_conversions();
}

static void ad_convert(void)
{
  if (ad.config & (1u << 16)) { /* temperature sensor */
    ad.data = (uint32_t)(0x800000 + (AD_TEMP_C + 273.0) * 2815.0);
    ad.status = 0x08;
  } else {
    int ch = ad.next_ch;
    ad.data = code_for(ch, now_s());
    ad.status = (uint8_t)ch;
    /* next enabled channel */
    int n = ch;
    for (int i = 0; i < 8; ++i) { n = (n + 1) % 8; if (n < 2 && channel_enabled(n)) break; }
    ad.next_ch = n;
  }
  if (g_ns >= ad.rail_from_ns && g_ns < ad.rail_to_ns) {
    /* Load cells at positive full scale; the temperature sensor (bipolar,
     * gain 1) at the bottom: the read that failed on the bench. */
    ad.data = (ad.config & (1u << 16)) ? 0u : 0xFFFFFFu;
    ad.status |= 0x40u; /* ERR */
  }
  ad.conv_ns = g_ns;
  ad.have_data = 1;
  g_exti_pending = 1; /* EXTI latches the falling edge even while the IRQ is masked */
  if (ad_md() == 1) { /* single: one conversion, then idle */
    ad.running = 0;
    ad.mode = (ad.mode & ~(7u << 21)) | (2u << 21);
  } else {
    ad.next_conv_ns = g_ns + ad_settle_ns();
  }
}

static void ad_load_data_read(int log_kind)
{
  ad.q[0] = (uint8_t)(ad.data >> 16);
  ad.q[1] = (uint8_t)(ad.data >> 8);
  ad.q[2] = (uint8_t)ad.data;
  ad.q[3] = ad.status;
  ad.qn = (ad.mode & (1u << 20)) ? 4 : 3;
  ad.qpos = 0;
  ad.phase = 2;
  if (log_kind == 0 && ad.have_data)
    g_conv_len += (size_t)snprintf(g_conv_buf + g_conv_len, sizeof g_conv_buf - g_conv_len,
                                   "%s[%.6f,%.6f,%d,%u]", g_conv_len ? "," : "", (double)ad.conv_ns / 1e9,
                                   now_s(), ad.status & 0x0F, ad.data);
  else if (log_kind == 1) g_discarded_reads++;
  else if (log_kind == 2) g_temp_reads++;
  ad.have_data = 0;
}

static uint8_t ad_xfer(uint8_t tx)
{
  ad.ff = tx == 0xFF ? ad.ff + 1 : 0;
  if (ad.ff >= 5) { ad_reset(); return 0xFF; }
  if (ad.phase == 2) {
    uint8_t r = ad.q[ad.qpos++];
    if (ad.qpos >= ad.qn) {
      ad.phase = 0;
      if (ad.read_is_exit) { ad.cread = 0; ad.read_is_exit = 0; }
    }
    return r;
  }
  if (ad.phase == 1) {
    ad.wval = (ad.wval << 8) | tx;
    if (--ad.wleft == 0) {
      ad.phase = 0;
      if (ad.wreg == 1) { ad.mode = ad.wval & 0xFFFFFFu; ad_restart_conversions(); }
      if (ad.wreg == 2) { ad.config = ad.wval & 0xFFFFFFu; ad_restart_conversions(); }
    }
    return 0xFF;
  }
  if (ad.cread) {
    if (!ad.have_data) return 0xFF;
    ad.read_is_exit = tx == 0x58;
    ad_load_data_read(ad.read_is_exit ? 1 : 0);
    return ad_xfer(0x00); /* first data byte goes out on this clock */
  }
  /* communications register */
  if (tx & 0x80u) return 0xFF;
  const int rd = (tx >> 6) & 1, reg = (tx >> 3) & 7;
  if (!rd) {
    ad.wreg = reg;
    ad.wleft = (reg == 5) ? 1 : 3;
    ad.wval = 0;
    ad.phase = 1;
  } else if (reg == 3) {
    if (tx & 0x04u) ad.cread = 1;
    else ad_load_data_read((ad.config & (1u << 16)) ? 2 : 0);
  } else {
    ad.q[0] = 0; ad.q[1] = 0; ad.q[2] = 0;
    ad.qn = reg == 0 ? 1 : 3;
    ad.qpos = 0;
    ad.phase = 2;
  }
  return 0xFF;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t t)
{
  (void)h; (void)t;
  for (uint16_t i = 0; i < len; ++i) {
    uint8_t r = ad_xfer(tx ? tx[i] : 0x00);
    if (rx) rx[i] = r;
    advance_to(g_ns + 1800u); /* 4.5 Mbit/s */
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h, uint8_t *d, uint16_t n, uint32_t t)
{
  return HAL_SPI_TransmitReceive(h, d, NULL, n, t);
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *h, uint8_t *d, uint16_t n, uint32_t t)
{
  /* The F1 HAL clocks the receive buffer's own contents out on MOSI. */
  uint8_t tx[16];
  memcpy(tx, d, n);
  return HAL_SPI_TransmitReceive(h, tx, d, n, t);
}

/* ---------------------------------------------------------------- UART + radio */
static uint32_t g_board_baud = 57600u;
static fake_sik_t g_modem;
static uint64_t g_tx_next_ns; /* DMA byte completion */
static int g_tx_active;
/* modem -> board bytes */
typedef struct { uint8_t b; uint64_t at; } rxb_t;
static rxb_t g_rxq[65536];
static size_t g_rxq_head, g_rxq_tail;
static uint64_t g_rxq_last_ns;
/* radio far end (UI) */
static char *g_ui_hex;
static size_t g_ui_hex_len, g_ui_hex_cap;
static uint64_t g_ui_bytes;

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h)
{
  g_board_baud = h->Init.BaudRate;
  host_usart1.SR = USART_SR_TC;
  return HAL_OK;
}

static uint64_t byte_ns(uint32_t baud) { return 10000000000ull / baud; }

/* Delivery timing at the UI: a mark (byte index, time) wherever a byte
 * arrives more than 20 ms after the one before. */
static char g_gap_buf[65536];
static size_t g_gap_len;
static uint64_t g_last_rx_ns;
/* Main-loop passes longer than 20 ms (the firmware blocked). */
static char g_stall_buf[16384];
static size_t g_stall_len;

static void ui_receive(void *ctx, uint8_t b)
{
  (void)ctx;
  if (g_last_rx_ns && g_ns - g_last_rx_ns > 20000000u && g_gap_len + 64 < sizeof g_gap_buf)
    g_gap_len += (size_t)snprintf(g_gap_buf + g_gap_len, 64, "%s[%zu,%.6f,%.1f]", g_gap_len ? "," : "",
                                  g_ui_hex_len / 2, (double)g_ns / 1e9, (double)(g_ns - g_last_rx_ns) / 1e6);
  g_last_rx_ns = g_ns;
  if (g_ui_hex_len + 3 > g_ui_hex_cap) {
    g_ui_hex_cap = g_ui_hex_cap ? g_ui_hex_cap * 2 : 1 << 20;
    g_ui_hex = realloc(g_ui_hex, g_ui_hex_cap);
  }
  g_ui_hex_len += (size_t)snprintf(g_ui_hex + g_ui_hex_len, 3, "%02x", b);
  g_ui_bytes++;
}

/* Queue bytes from the modem to the board, paced at the modem baud,
 * the first arriving no earlier than at_ns. */
static void to_board(const uint8_t *d, size_t n, uint64_t at_ns)
{
  uint64_t t = at_ns > g_rxq_last_ns ? at_ns : g_rxq_last_ns;
  for (size_t i = 0; i < n; ++i) {
    t += byte_ns(g_modem.modem_baud);
    g_rxq[g_rxq_tail % 65536].b = d[i];
    g_rxq[g_rxq_tail % 65536].at = t;
    g_rxq_tail++;
  }
  g_rxq_last_ns = t;
}

static void pump_modem_replies(void)
{
  uint8_t buf[256];
  size_t n = 0;
  while (fake_sik_pending(&g_modem) && n < sizeof buf) buf[n++] = fake_sik_pop(&g_modem);
  if (n) to_board(buf, n, g_ns + 200000u); /* SiK answers within ~0.2 ms */
}

static void tx_dma_step(void)
{
  if (!(host_dma1_ch4.CCR & DMA_CCR_EN) || host_dma1_ch4.CNDTR == 0u) { g_tx_active = 0; return; }
  if (!g_tx_active) { g_tx_active = 1; g_tx_next_ns = g_ns + byte_ns(g_board_baud); }
}

/* ---------------------------------------------------------------- event loop */
static void run_isrs(void)
{
  if (host_primask || g_in_isr) return;
  g_in_isr = 1;
  if (g_dma4_pending) { g_dma4_pending = 0; DMA1_Channel4_IRQHandler(); host_dma1.ISR = 0; }
  if (g_exti_pending && g_exti_enabled) { g_exti_pending = 0; htfp_app_drdy_isr(); }
  g_in_isr = 0;
}

/* While the board boots, the UI is already running: a TIME_SYNC every 1 s
 * (never 1 s of quiet for the radio check, as on the bench). */
static int g_boot_syncs;
/* "deaf" run: a radio already at 115200 in data mode that never answers +++
 * (as on the bench, 2026-12-07): everything the board sends goes to the UI. */
static int g_deaf_modem;
static uint64_t g_boot_sync_ns;
static void boot_time_sync(void);

static void advance_to(uint64_t target)
{
  for (;;) {
    tx_dma_step();
    if (g_boot_syncs && g_ns >= g_boot_sync_ns) {
      g_boot_sync_ns += 1000000000u;
      boot_time_sync();
    }
    uint64_t next = target;
    if (g_boot_syncs && g_boot_sync_ns < next) next = g_boot_sync_ns;
    if (ad.running && ad.next_conv_ns < next) next = ad.next_conv_ns;
    if (g_tx_active && g_tx_next_ns < next) next = g_tx_next_ns;
    if (g_rxq_head != g_rxq_tail && g_rxq[g_rxq_head % 65536].at < next) next = g_rxq[g_rxq_head % 65536].at;
    if (next > target) next = target;
    g_ns = next;
    host_dwt.CYCCNT = (uint32_t)((g_ns * 72u) / 1000u);
    if (ad.running && ad.next_conv_ns <= g_ns) {
      if (g_ns >= ad.stall_from_ns && g_ns < ad.stall_to_ns) ad.next_conv_ns = g_ns + ad_settle_ns();
      else ad_convert();
    }
    if (g_tx_active && g_tx_next_ns <= g_ns) {
      const uint8_t *src = (const uint8_t *)host_dma1_ch4.CMAR;
      if (g_deaf_modem) {
        if (g_board_baud == g_modem.modem_baud) ui_receive(NULL, *src); /* straight over the air */
      } else {
        fake_sik_from_host(&g_modem, g_board_baud, *src, g_ns);
      }
      host_dma1_ch4.CMAR++;
      if (--host_dma1_ch4.CNDTR == 0u) {
        g_tx_active = 0;
        host_dma1.ISR |= DMA_ISR_TCIF4;
        g_dma4_pending = 1;
      } else {
        g_tx_next_ns += byte_ns(g_board_baud);
      }
      pump_modem_replies();
    }
    if (g_rxq_head != g_rxq_tail && g_rxq[g_rxq_head % 65536].at <= g_ns) {
      const uint8_t b = g_rxq[g_rxq_head % 65536].b;
      g_rxq_head++;
      if (g_board_baud == g_modem.modem_baud && (host_usart1.CR1 & USART_CR1_RXNEIE)) {
        host_usart1.DR = b;
        host_usart1.SR |= USART_SR_RXNE;
        if (!host_primask && !g_in_isr) {
          g_in_isr = 1;
          htfp_uart_irq();
          g_in_isr = 0;
        }
        host_usart1.SR &= ~USART_SR_RXNE;
      }
    }
    adc1_update();
    run_isrs();
    if (g_ns >= target) break;
  }
}

/* ---------------------------------------------------------------- scenario */
#define UTC_K 1764000000000000LL /* the UI clock: utc_us = sim_us + UTC_K */
static char g_sync_buf[1 << 14];
static unsigned g_boot_sync_frames;
static size_t g_sync_len;

static void ui_send_frame(uint8_t type, const uint8_t *p, size_t n, uint64_t air_delay_ns)
{
  uint8_t fr[HTFP_MAX_PAYLOAD + HTFP_FRAME_OVERHEAD];
  const size_t len = htfp_frame(type, p, n, fr);
  to_board(fr, len, g_ns + air_delay_ns);
}

static void ui_time_sync(uint64_t air_delay_ns)
{
  uint8_t p[8];
  const uint64_t sent_ns = g_ns;
  htfp_put64(p, (uint64_t)((int64_t)(g_ns / 1000u) + UTC_K));
  ui_send_frame(HTFP_T_TIME_SYNC, p, 8, air_delay_ns);
  /* The board stamps the frame's last byte. */
  g_sync_len += (size_t)snprintf(g_sync_buf + g_sync_len, sizeof g_sync_buf - g_sync_len, "%s[%.6f,%llu]",
                                 g_sync_len ? "," : "", (double)sent_ns / 1e9,
                                 (unsigned long long)((g_rxq_last_ns - sent_ns) / 1000u));
}

static void boot_time_sync(void)
{
  uint8_t p[8];
  htfp_put64(p, (uint64_t)((int64_t)(g_ns / 1000u) + UTC_K));
  ui_send_frame(HTFP_T_TIME_SYNC, p, 8, 5000000u);
  g_boot_sync_frames++;
}

static void ui_command(uint8_t seq, char cmd, int on)
{
  const uint8_t p[3] = {seq, (uint8_t)cmd, (uint8_t)(on ? 1 : 2)};
  ui_send_frame(HTFP_T_COMMAND, p, 3, 8000000u);
}

static void ui_config(uint16_t fs, int pressure_flag) /* flag -1: not sent */
{
  uint8_t p[3];
  htfp_put16(p, fs);
  p[2] = (uint8_t)(pressure_flag > 0 ? 1 : 0);
  ui_send_frame(HTFP_T_CONFIG, p, pressure_flag < 0 ? 2u : 3u, 8000000u);
}

int main(int argc, char **argv)
{
  srand(7);
  g_deaf_modem = argc > 1 && strcmp(argv[1], "deaf") == 0;
  if (g_deaf_modem) fake_sik_init(&g_modem, 115200u, 115, 224, 47);
  else fake_sik_init(&g_modem, 57600u, 57, 64, 25); /* factory SiK modem */
  g_modem.data_out = ui_receive;
  ad_reset();
  ad.resets = 0;

  g_boot_syncs = 1;
  g_boot_sync_ns = 300000000u;
  htfp_app_init();
  g_boot_syncs = 0;
  const double boot_done_s = now_s();

  /* Main loop with a scenario (times after boot); each pass costs ~20 µs. */
  const double t0 = boot_done_s;
  const double end_s = t0 + 48.0;
  double next_sync = t0 + 1.0;
  int stage = 0;
  static const unsigned sync_delay_ms[] = {14, 5, 22, 9, 3, 17, 11, 25, 6, 13};
  unsigned k = 0;
  while (now_s() < end_s) {
    const uint64_t pass_from = g_ns;
    htfp_app_poll();
    if (g_ns - pass_from > 20000000u && g_stall_len + 48 < sizeof g_stall_buf)
      g_stall_len += (size_t)snprintf(g_stall_buf + g_stall_len, 48, "%s[%.6f,%.1f]", g_stall_len ? "," : "",
                                      (double)pass_from / 1e9, (double)(g_ns - pass_from) / 1e6);
    advance_to(g_ns + 20000u);
    const double t = now_s() - t0;
    if (now_s() >= next_sync) {
      ui_time_sync((uint64_t)sync_delay_ms[k++ % 10] * 1000000u);
      next_sync += 1.0;
    }
    if (stage == 0 && t >= 3.0) { ui_command(1, 'T', 1); stage++; }
    else if (stage == 1 && t >= 4.0) {
      static const uint8_t junk[] = {0x00, 0xA5, 0x5A, 0x81, 0x03, 0x00, 1, 'I', 1, 0xDE, 0xAD, 0x13, 0xA5};
      to_board(junk, sizeof junk, g_ns + 5000000u); /* includes a COMMAND I with a bad CRC */
      stage++;
    }
    else if (stage == 2 && t >= 5.0) { ui_config(1, -1); stage++; }
    else if (stage == 3 && t >= 9.0) { ui_command(2, 'I', 1); stage++; }
    else if (stage == 4 && t >= 10.0) { ui_config(3, 1); stage++; } /* refused: firing */
    else if (stage == 5 && t >= 11.0) { ui_command(3, 'X', 1); stage++; } /* unknown command */
    else if (stage == 6 && t >= 22.0) { ui_config(0, 1); stage++; } /* tank PT off (valve board has it) */
    else if (stage == 7 && t >= 24.0) {
      ad.stall_from_ns = g_ns;
      ad.stall_to_ns = g_ns + 600000000u; /* AD7193 stops converting for 0.6 s */
      stage++;
    }
    else if (stage == 8 && t >= 29.0) { ui_config(0, 0); stage++; } /* tank PT back on */
    else if (stage == 9 && t >= 31.0) { ui_command(4, 'I', 1); stage++; } /* fire again ... */
    else if (stage == 10 && t >= 33.0) { ui_command(5, 'I', 0); stage++; } /* ... and abort */
    else if (stage == 11 && t >= 36.0) { /* the bench's loose cable: every result railed for 11 s */
      ad.rail_from_ns = g_ns;
      ad.rail_to_ns = g_ns + 11000000000ull;
      stage++;
    }
  }

  printf("{\"boot_done_s\":%.6f,\"end_s\":%.6f,\"utc_k\":%lld,\"boot_syncs\":%u,", boot_done_s, now_s(),
         (long long)UTC_K, g_boot_sync_frames);
  printf("\"modem\":{\"baud\":%u,\"saves\":%d,\"resets\":%d,\"air\":%d,\"netid\":%d,\"ecc\":%d,\"txpower\":%d},",
         g_modem.modem_baud, g_modem.saves, g_modem.resets,
         fake_sik_param(&g_modem, g_modem.saved, "AIR_SPEED")->value,
         fake_sik_param(&g_modem, g_modem.saved, "NETID")->value,
         fake_sik_param(&g_modem, g_modem.saved, "ECC")->value,
         fake_sik_param(&g_modem, g_modem.saved, "TXPOWER")->value);
  printf("\"adc1_scan_ok\":%d,\"ad_resets\":%u,\"temp_reads\":%u,\"discarded_reads\":%u,\"ad_temp_c\":%.1f,",
         g_adc1_scan_ok, ad.resets, g_temp_reads, g_discarded_reads, AD_TEMP_C);
  printf("\"gpio\":[%s],\"syncs\":[%s],\"conversions\":[%s],", g_gpio_buf, g_sync_buf, g_conv_buf);
  printf("\"ui_gaps\":[%s],\"poll_stalls\":[%s],", g_gap_buf, g_stall_buf);
  printf("\"ui_stream\":\"%.*s\"}\n", (int)g_ui_hex_len, g_ui_hex ? g_ui_hex : "");
  return 0;
}
