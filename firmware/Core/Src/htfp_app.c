#include "htfp_app.h"

#include "ad7193.h"
#include "htfp_board.h"
#include "htfp_codec.h"
#include "htfp_logic.h"
#include "main.h"
#include "rfd_profile.h"

#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern SPI_HandleTypeDef hspi1;

#define AD_VREF 3.3f
#define AD_GAIN 128u
#define BLOCK_MAX_AGE_US 50000u
#define STATUS_PERIOD_MS 200u
#define HELLO_PERIOD_MS 10000u
#define AD_WATCHDOG_MS 250u
#define AD_RESTART_BACKOFF_MS 5000u /* a restart blocks ~0.9 s; never back to back */
#define AD_TEMP_TIMEOUT_MS 50u
/* After a failed temperature read: try again this much later, not every
 * period (a railed reference fails it every time). */
#define AD_TEMP_RETRY_MS 60000u

/* Battery divider calibration (unchanged from the old firmware):
 * ADC 1577 -> 14 V, ADC 1464 -> 13 V, then a gain and offset trim. */
#define BATTERY_AVG_SAMPLES 32u
#define BATTERY_SLOPE ((14.0f - 13.0f) / (1577.0f - 1464.0f))
#define BATTERY_OFFSET (14.0f - (BATTERY_SLOPE * 1577.0f))
#define BATTERY_GAIN_TRIM (14.0f / 13.2f)
#define BATTERY_OFFSET_TRIM (-0.1f)

/* STM32F103 internal sensors (datasheet typicals). */
#define VREFINT_V 1.20f
#define TS_V25 1.43f
#define TS_SLOPE_V_PER_C 0.0043f
#define TEMP_UNKNOWN 0x7FFF

static AD7193_HandleTypeDef g_ad;
static volatile uint8_t g_drdy;
static volatile uint16_t g_adc1[3]; /* IN0 pressure, IN16 die temp, IN17 VREFINT */

static htfp_block_t g_block;
static uint16_t g_block_seq;
static uint8_t g_pending_flags;
static uint16_t g_ad_fs = HTFP_AD7193_DEFAULT_FS;
#define CFG_NO_PRESSURE 0x01u
static uint8_t g_cfg_flags; /* CONFIG flags (CFG_*) */
static uint32_t g_last_drdy_ms;
static uint32_t g_last_restart_ms;
static uint32_t g_ad_temp_due_ms;
static int16_t g_ad_temp_c10 = TEMP_UNKNOWN;
static uint8_t g_ad_restarts;
static uint16_t g_ad_errors;

static htfp_seq_t g_seq;
static htfp_timesync_t g_sync;
static htfp_reader_t g_reader;
static uint8_t g_radio_result = RFD_NOT_RUN;

static uint32_t g_blocks_sent, g_blocks_dropped, g_tx_bytes;
static uint16_t g_rx_frames, g_rx_rejected, g_commands;
static uint32_t g_status_due_ms, g_hello_due_ms;

static uint32_t g_batt_accum;
static uint8_t g_batt_count;
static float g_battery_v;

static uint8_t g_frame[HTFP_MAX_PAYLOAD + HTFP_FRAME_OVERHEAD];

/* ---------------------------------------------------------------- send */
static bool send(uint8_t type, const uint8_t *payload, size_t len)
{
  const size_t n = htfp_frame(type, payload, len, g_frame);
  if (n == 0u || !htfp_uart_write(g_frame, n)) return false;
  g_tx_bytes += (uint32_t)n;
  return true;
}

/* ---------------------------------------------------------------- outputs */
typedef struct {
  GPIO_TypeDef *port;
  uint16_t pin;
  uint8_t bit;
  uint8_t cmd;
} output_t;

static const output_t k_outputs[] = {
    {IGINITER_GPIO_Port, IGINITER_Pin, HTFP_OUT_IGNITER, 'I'},
    {PILOT_VALVE_GPIO_Port, PILOT_VALVE_Pin, HTFP_OUT_PILOT, 'P'},
    {TANKS_GPIO_Port, TANKS_Pin, HTFP_OUT_TANKS, 'T'},
    {SPARE_GPIO_Port, SPARE_Pin, HTFP_OUT_SPARE, 'S'},
};

static void apply_outputs(void)
{
  for (unsigned i = 0; i < sizeof k_outputs / sizeof k_outputs[0]; ++i)
    HAL_GPIO_WritePin(k_outputs[i].port, k_outputs[i].pin,
                      (g_seq.outputs & k_outputs[i].bit) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t read_outputs(void)
{
  uint8_t bits = 0;
  for (unsigned i = 0; i < sizeof k_outputs / sizeof k_outputs[0]; ++i)
    if (HAL_GPIO_ReadPin(k_outputs[i].port, k_outputs[i].pin) == GPIO_PIN_SET) bits |= k_outputs[i].bit;
  return bits;
}

static void send_ack(uint8_t seq, uint8_t cmd, uint8_t result)
{
  const uint8_t bit = htfp_out_bit(cmd);
  const uint8_t p[5] = {seq, cmd, (uint8_t)((read_outputs() & bit) ? 1u : 0u), result, (uint8_t)g_seq.state};
  (void)send(HTFP_T_ACK, p, sizeof p);
}

/* ---------------------------------------------------------------- AD7193 */
static uint32_t ad_config_word(void)
{
  return AD7193_CONFIG_CHOP(0) | AD7193_CONFIG_REFSEL(0) | AD7193_CONFIG_PSEUDO(0) |
         AD7193_CONFIG_SHORT(0) | AD7193_CONFIG_TEMP(0) | AD7193_CONFIG_CH1(1) | AD7193_CONFIG_CH0(1) |
         AD7193_CONFIG_BURN(0) | AD7193_CONFIG_REFDET(0) | AD7193_CONFIG_BUF(1) | AD7193_CONFIG_UB(0) |
         AD7193_CONFIG_G2(1) | AD7193_CONFIG_G1(1) | AD7193_CONFIG_G0(1); /* gain 128, bipolar */
}

static uint32_t ad_mode_word(uint32_t md, uint16_t fs)
{
  return AD7193_MODE_MD2((md >> 2) & 1u) | AD7193_MODE_MD1((md >> 1) & 1u) | AD7193_MODE_MD0(md & 1u) |
         AD7193_MODE_DAT_STA(1) | AD7193_MODE_CLK1(0) | AD7193_MODE_CLK0(0) | AD7193_MODE_AVG1(0) |
         AD7193_MODE_AVG0(0) | AD7193_MODE_SINC3(0) | AD7193_MODE_ENPAR(0) | AD7193_MODE_CLK_DIV(0) |
         AD7193_MODE_SINGLE(1) | AD7193_MODE_REJ60(0) | AD7193_MODE_FS(fs);
}

/* The proven start-up path of the old firmware (takes about 0.9 s). */
static bool ad_start(void)
{
  HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
  bool ok = AD7193_Init(&g_ad, &hspi1, ADC_CS_GPIO_Port, ADC_CS_Pin, DATA_READY_GPIO_Port, DATA_READY_Pin,
                        AD_VREF, AD_GAIN) == HAL_OK &&
            AD7193_Reset(&g_ad) == HAL_OK &&
            AD7193_Configure(&g_ad, ad_config_word(), ad_mode_word(0u, g_ad_fs)) == HAL_OK &&
            AD7193_EnableContinuousRead(&g_ad) == HAL_OK;
  AD7193_SetCSlowForTheInterruptToWork(&g_ad);
  g_drdy = 0;
  __HAL_GPIO_EXTI_CLEAR_IT(DATA_READY_Pin);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  g_last_drdy_ms = HAL_GetTick();
  return ok;
}

static void ad_restart(void)
{
  g_last_restart_ms = HAL_GetTick();
  if (g_ad_restarts < 255u) g_ad_restarts++;
  g_pending_flags |= HTFP_BLOCK_FLAG_DROPPED;
  (void)ad_start();
}

static bool wait_rdy_low(uint32_t timeout_ms)
{
  const uint32_t start = HAL_GetTick();
  while (HAL_GPIO_ReadPin(DATA_READY_GPIO_Port, DATA_READY_Pin) == GPIO_PIN_SET)
    if (HAL_GetTick() - start >= timeout_ms) return false;
  return true;
}

/* Read the AD7193 die temperature between two load-cell conversions: leave
 * continuous read, one single conversion of the temperature sensor, then
 * restore the load-cell setup. A few ms without load-cell samples; any
 * failure falls back to the full restart. */
static bool ad_read_temperature(void)
{
  HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
  bool ok = wait_rdy_low(AD_TEMP_TIMEOUT_MS);
  if (ok) {
    /* 0x58 (read data) while RDY is low ends continuous read after this read. */
    uint8_t tx[4] = {0x58, 0, 0, 0}, rx[4];
    ok = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 4, 10) == HAL_OK;
  }
  const uint32_t temp_config = AD7193_CONFIG_TEMP(1) | AD7193_CONFIG_BUF(1); /* gain 1, bipolar */
  ok = ok && AD7193_WriteReg(&g_ad, AD7193_CONFIG_REG_ADDR, temp_config) == HAL_OK &&
       AD7193_WriteReg(&g_ad, AD7193_MODE_REG_ADDR, ad_mode_word(1u, g_ad_fs)) == HAL_OK; /* single */
  uint32_t code = 0;
  bool temp_ok = false;
  if (ok) {
    HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET);
    temp_ok = wait_rdy_low(AD_TEMP_TIMEOUT_MS);
    if (temp_ok) {
      uint8_t tx[5] = {0x58, 0, 0, 0, 0}, rx[5];
      temp_ok = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 5, 10) == HAL_OK;
      code = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
    }
    /* A railed code is no temperature (e.g. the reference is down). */
    temp_ok = temp_ok && code != 0u && code != 0xFFFFFFu;
    /* CS stays low: the driver never raises it (continuous read needs that). */
  }
  /* Restore the load-cell configuration and continuous read, whatever the
   * temperature read did: only a failed restore needs the full restart. */
  ok = AD7193_WriteReg(&g_ad, AD7193_CONFIG_REG_ADDR, ad_config_word()) == HAL_OK &&
       AD7193_WriteReg(&g_ad, AD7193_MODE_REG_ADDR, ad_mode_word(0u, g_ad_fs)) == HAL_OK;
  if (ok) {
    const uint8_t cread = 0x5C;
    HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET);
    ok = HAL_SPI_Transmit(&hspi1, (uint8_t *)&cread, 1, 10) == HAL_OK; /* CS stays low */
  }
  g_pending_flags |= HTFP_BLOCK_FLAG_DROPPED; /* the stream has a short gap */
  if (temp_ok) {
    /* Bipolar, gain 1: K = (code - 0x800000) / 2815 - 273 (datasheet). */
    const float c = ((float)((int32_t)code - 0x800000) / 2815.0f) - 273.0f;
    g_ad_temp_c10 = (int16_t)(c * 10.0f);
  } else {
    g_ad_temp_c10 = TEMP_UNKNOWN;
  }
  if (ok) {
    g_drdy = 0;
    __HAL_GPIO_EXTI_CLEAR_IT(DATA_READY_Pin);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    g_last_drdy_ms = HAL_GetTick();
  } else {
    ad_restart();
  }
  return temp_ok;
}

/* ---------------------------------------------------------------- blocks */
static void block_flush(void)
{
  static uint8_t payload[HTFP_MAX_PAYLOAD];
  if (g_block.n == 0u) return;
  g_block.seq = g_block_seq++;
  g_block.ad_fs = g_ad_fs;
  g_block.flags |= g_pending_flags;
  if (g_cfg_flags & CFG_NO_PRESSURE) g_block.flags |= HTFP_BLOCK_FLAG_NO_PRESSURE;
  int64_t off;
  if (htfp_timesync_offset(&g_sync, g_block.t_first_us, &off)) g_block.flags |= HTFP_BLOCK_FLAG_TIME_SYNC;
  const size_t len = htfp_encode_block(&g_block, payload);
  if (len && send(HTFP_T_DATA_BLOCK, payload, len)) {
    g_blocks_sent++;
    g_pending_flags = 0;
  } else {
    g_blocks_dropped++;
    g_pending_flags = HTFP_BLOCK_FLAG_DROPPED;
  }
  g_block.n = 0;
  g_block.flags = 0;
}

static void on_conversion(void)
{
  uint32_t code = 0;
  uint8_t status = 0;
  HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
  const HAL_StatusTypeDef r =
      AD7193_ReadData_WithContinuousReadMode_WithCSPinALwaysLowToMakeTheInterruptWork_WithDAT_STAModeSet(
          &g_ad, &code, &status);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  const uint64_t now_us = htfp_now_us();
  g_last_drdy_ms = HAL_GetTick();
  if (r != HAL_OK) return;
  const uint8_t ch = status & 0x0Fu;
  if (status & 0x40u) { /* ERR */
    g_block.flags |= HTFP_BLOCK_FLAG_AD_ERROR;
    if (ch == 0u) g_block.flags |= HTFP_BLOCK_FLAG_AD_ERROR_CH0;
    else if (ch == 1u) g_block.flags |= HTFP_BLOCK_FLAG_AD_ERROR_CH1;
    if (g_ad_errors < 0xFFFFu) g_ad_errors++;
  }
  if (ch > 1u) return; /* only CH0/CH1 are enabled */
  if (g_block.n == 0u) g_block.t_first_us = now_us;
  g_block.channel[g_block.n] = ch;
  g_block.code[g_block.n] = code & 0xFFFFFFu;
  g_block.iadc[g_block.n] = (uint16_t)(g_adc1[0] & 0x0FFFu);
  g_block.t_last_us = now_us;
  if (++g_block.n >= HTFP_BLOCK_MAX_CONV) block_flush();
}

/* ---------------------------------------------------------------- sensors */
static void battery_poll(void)
{
  if (HAL_ADC_Start(&hadc2) != HAL_OK) return;
  if (HAL_ADC_PollForConversion(&hadc2, 1) == HAL_OK) {
    g_batt_accum += HAL_ADC_GetValue(&hadc2);
    if (++g_batt_count >= BATTERY_AVG_SAMPLES) {
      const float raw = (float)g_batt_accum / (float)BATTERY_AVG_SAMPLES;
      float v = ((BATTERY_SLOPE * raw) + BATTERY_OFFSET) * BATTERY_GAIN_TRIM + BATTERY_OFFSET_TRIM;
      g_battery_v = v < 0.0f ? 0.0f : v;
      g_batt_accum = 0;
      g_batt_count = 0;
    }
  }
  (void)HAL_ADC_Stop(&hadc2);
}

/* ADC1 scans IN0 (tank pressure), IN16 (die temperature) and IN17 (VREFINT)
 * continuously into g_adc1 by DMA. */
static void adc1_start(void)
{
  ADC_ChannelConfTypeDef c = {0};
  (void)HAL_ADC_Stop_DMA(&hadc1);
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 3;
  (void)HAL_ADC_Init(&hadc1);
  c.Channel = ADC_CHANNEL_0;
  c.Rank = ADC_REGULAR_RANK_1;
  c.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  (void)HAL_ADC_ConfigChannel(&hadc1, &c);
  c.Channel = ADC_CHANNEL_TEMPSENSOR; /* needs >= 17.1 us */
  c.Rank = ADC_REGULAR_RANK_2;
  c.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  (void)HAL_ADC_ConfigChannel(&hadc1, &c);
  c.Channel = ADC_CHANNEL_VREFINT;
  c.Rank = ADC_REGULAR_RANK_3;
  (void)HAL_ADC_ConfigChannel(&hadc1, &c);
  (void)HAL_ADCEx_Calibration_Start(&hadc1);
  (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc1, 3);
}

static uint16_t vdda_mv(void)
{
  const uint16_t vref = g_adc1[2];
  return vref ? (uint16_t)(VREFINT_V * 4095.0f * 1000.0f / (float)vref) : 0u;
}

static int16_t mcu_temp_c10(void)
{
  const uint16_t mv = vdda_mv();
  if (!mv || !g_adc1[1]) return TEMP_UNKNOWN;
  const float vsense = (float)g_adc1[1] * (float)mv / 4095.0f / 1000.0f;
  return (int16_t)(((TS_V25 - vsense) / TS_SLOPE_V_PER_C + 25.0f) * 10.0f);
}

/* ---------------------------------------------------------------- status */
static void send_status(void)
{
  uint8_t p[61];
  const uint64_t now_us = htfp_now_us();
  const uint32_t now_ms = HAL_GetTick();
  int64_t off = 0;
  const bool synced = htfp_timesync_offset(&g_sync, now_us, &off);
  uint32_t age = 0xFFFFFFFFu;
  if (g_sync.received) {
    const uint64_t a = (now_us - g_sync.last_rx_us) / 1000u;
    age = a > 0xFFFFFFFEu ? 0xFFFFFFFEu : (uint32_t)a;
  }
  p[0] = HTFP_PROTOCOL_VERSION;
  p[1] = (uint8_t)g_seq.state;
  p[2] = read_outputs();
  p[3] = synced ? 1u : 0u;
  htfp_put64(p + 4, now_us);
  htfp_put64(p + 12, (uint64_t)(synced ? off : 0));
  htfp_put32(p + 20, age);
  htfp_put32(p + 24, htfp_seq_fire_age(&g_seq, now_ms));
  htfp_put16(p + 28, (uint16_t)(g_battery_v * 1000.0f));
  htfp_put16(p + 30, (uint16_t)mcu_temp_c10());
  htfp_put16(p + 32, (uint16_t)g_ad_temp_c10);
  htfp_put16(p + 34, vdda_mv());
  htfp_put32(p + 36, g_blocks_sent);
  htfp_put32(p + 40, g_blocks_dropped);
  htfp_put32(p + 44, g_tx_bytes);
  htfp_put16(p + 48, g_rx_frames);
  htfp_put16(p + 50, (uint16_t)(g_rx_rejected + (uint16_t)g_reader.rejected));
  htfp_put16(p + 52, g_commands);
  htfp_put16(p + 54, g_ad_errors);
  htfp_put16(p + 56, g_ad_fs);
  p[58] = g_radio_result;
  p[59] = g_ad_restarts;
  p[60] = g_cfg_flags;
  (void)send(HTFP_T_STATUS, p, sizeof p);
}

static void send_hello(void)
{
  uint8_t p[24] = {0};
  p[0] = HTFP_PROTOCOL_VERSION;
  p[1] = HTFP_FW_MAJOR;
  p[2] = HTFP_FW_MINOR;
  p[3] = g_radio_result;
  htfp_put32(p + 4, htfp_uart_baud());
  strncpy((char *)p + 8, RFD_PROFILE_NAME, 15);
  (void)send(HTFP_T_HELLO, p, sizeof p);
}

/* ---------------------------------------------------------------- RX */
static void handle_frame(uint64_t rx_us)
{
  const uint8_t *p = g_reader.payload;
  const uint16_t len = g_reader.len;
  g_rx_frames++;
  switch (g_reader.type) {
  case HTFP_T_COMMAND:
    if (len < 3u || p[0] == 0u) break;
    {
      const htfp_cmd_result_t r = htfp_seq_command(&g_seq, p[1], p[2], HAL_GetTick());
      apply_outputs();
      if (r == HTFP_CMD_DONE) g_commands++;
      send_ack(p[0], p[1], (uint8_t)r);
    }
    return;
  case HTFP_T_TIME_SYNC:
    if (len < 8u) break;
    htfp_timesync_add(&g_sync, htfp_get64(p), rx_us);
    return;
  case HTFP_T_CONFIG:
    if (len < 2u) break;
    {
      const uint16_t fs = htfp_get16(p);
      if (fs <= 1023u && g_seq.state == HTFP_STATE_IDLE) {
        block_flush();
        if (len >= 3u) g_cfg_flags = p[2] & CFG_NO_PRESSURE;
        if (fs != 0u && fs != g_ad_fs) {
          g_ad_fs = fs;
          (void)ad_start();
          g_pending_flags |= HTFP_BLOCK_FLAG_DROPPED;
        }
      }
    }
    return;
  default:
    break;
  }
  g_rx_rejected++;
}

static void rx_poll(void)
{
  uint8_t b;
  uint64_t t;
  while (htfp_uart_pop(&b, &t))
    if (htfp_reader_push(&g_reader, b)) handle_frame(t); /* t: the frame's last byte */
}

/* ---------------------------------------------------------------- API */
void htfp_app_drdy_isr(void) { g_drdy = 1; }

void htfp_app_init(void)
{
  htfp_time_init();
  htfp_seq_init(&g_seq);
  htfp_timesync_init(&g_sync);
  htfp_reader_init(&g_reader);
  apply_outputs(); /* everything off */

  htfp_uart_init(RFD_PROFILE_BAUD);
#if HTFP_RADIO_CHECK
  {
    static const rfd_target_t targets[RFD_PROFILE_TARGET_COUNT] = {
#define X(i) {k_rfd_profile_targets[i].name, k_rfd_profile_targets[i].value}
        X(0), X(1), X(2), X(3), X(4), X(5), X(6), X(7), X(8), X(9)
#undef X
    };
    _Static_assert(RFD_PROFILE_TARGET_COUNT == 10u, "update the target list above");
    const rfd_profile_t profile = {RFD_PROFILE_BAUD, k_rfd_profile_probe_bauds, RFD_PROFILE_PROBE_COUNT,
                                   targets, RFD_PROFILE_TARGET_COUNT, RFD_PROFILE_GUARD_MS,
                                   RFD_PROFILE_REPLY_MS};
    g_radio_result = (uint8_t)rfd_sik_check(htfp_uart_modem_io(), &profile, NULL);
    if (g_radio_result == RFD_NO_MODEM) {
      /* Powered up together, the radio may still be booting: once more. */
      HAL_Delay(1500u);
      g_radio_result = (uint8_t)rfd_sik_check(htfp_uart_modem_io(), &profile, NULL);
    }
  }
#endif

  (void)HAL_ADCEx_Calibration_Start(&hadc2);
  adc1_start();
  (void)ad_start();
  g_last_restart_ms = HAL_GetTick();
  g_ad_temp_due_ms = HAL_GetTick() + 1000u;
  g_status_due_ms = HAL_GetTick();
  g_hello_due_ms = HAL_GetTick();
}

void htfp_app_poll(void)
{
  rx_poll();
  /* Read the tick after the commands: a fire stamps its own tick, and the
   * sequence must never see a "now" older than that. */
  const uint32_t now = HAL_GetTick();

  const uint8_t changed = htfp_seq_poll(&g_seq, now);
  if (changed) {
    apply_outputs();
    for (unsigned i = 0; i < sizeof k_outputs / sizeof k_outputs[0]; ++i)
      if (changed & k_outputs[i].bit) send_ack(0, k_outputs[i].cmd, 0);
  }

  if (g_drdy) {
    g_drdy = 0;
    on_conversion();
  }
  if (g_block.n && htfp_now_us() - g_block.t_first_us >= BLOCK_MAX_AGE_US) block_flush();

  /* No conversions: restart the AD7193, never while the sequence runs. */
  if ((int32_t)(now - g_last_drdy_ms) > (int32_t)AD_WATCHDOG_MS &&
      (int32_t)(now - g_last_restart_ms) > (int32_t)AD_RESTART_BACKOFF_MS &&
      g_seq.state == HTFP_STATE_IDLE)
    ad_restart();

#if HTFP_AD7193_TEMP_PERIOD_MS
  if ((int32_t)(now - g_ad_temp_due_ms) >= 0) {
    g_ad_temp_due_ms = now + HTFP_AD7193_TEMP_PERIOD_MS;
    if (g_seq.state == HTFP_STATE_IDLE) {
      block_flush();
      if (!ad_read_temperature()) g_ad_temp_due_ms = now + AD_TEMP_RETRY_MS;
    }
  }
#endif

  battery_poll();

  if ((int32_t)(now - g_status_due_ms) >= 0) {
    g_status_due_ms = now + STATUS_PERIOD_MS;
    send_status();
  }
  if ((int32_t)(now - g_hello_due_ms) >= 0) {
    g_hello_due_ms = now + HELLO_PERIOD_MS;
    send_hello();
  }
}
