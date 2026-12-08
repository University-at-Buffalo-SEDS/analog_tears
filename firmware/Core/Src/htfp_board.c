#include "htfp_board.h"

#include "main.h"

#include <string.h>

extern UART_HandleTypeDef huart1;

/* A DMA address register value (the host test HAL keeps full pointers). */
#ifndef HTFP_DMA_ADDR
#define HTFP_DMA_ADDR(p) ((uint32_t)(uintptr_t)(p))
#endif

/* ---- microsecond clock ---- */
static uint64_t g_cycles;
static uint32_t g_last_cyccnt;
static uint32_t g_cycles_per_us = 72u;

void htfp_time_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  g_cycles = 0u;
  g_last_cyccnt = 0u;
  g_cycles_per_us = SystemCoreClock / 1000000u;
  if (g_cycles_per_us == 0u) g_cycles_per_us = 1u;
}

uint64_t htfp_now_us(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t c = DWT->CYCCNT;
  g_cycles += (uint32_t)(c - g_last_cyccnt);
  g_last_cyccnt = c;
  const uint64_t cycles = g_cycles;
  __set_PRIMASK(primask);
  return cycles / g_cycles_per_us;
}

/* ---- USART1 ---- */
#define RX_RING 256u /* power of two */
#define TX_RING 2048u

static volatile uint8_t g_rx[RX_RING];
static volatile uint32_t g_rx_t[RX_RING]; /* low 32 bits of board µs */
static volatile uint32_t g_rx_head, g_rx_tail;
static volatile uint32_t g_rx_overruns;

static uint8_t g_tx[TX_RING];
static volatile uint32_t g_tx_head;   /* next free (main loop) */
static volatile uint32_t g_tx_tail;   /* next to send (DMA side) */
static volatile uint32_t g_tx_inflight;
static uint32_t g_baud;

static void tx_kick(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (g_tx_inflight == 0u && g_tx_head != g_tx_tail) {
    const uint32_t tail = g_tx_tail % TX_RING;
    uint32_t n = g_tx_head - g_tx_tail;
    if (n > TX_RING - tail) n = TX_RING - tail; /* up to the end of the ring */
    g_tx_inflight = n;
    DMA1_Channel4->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = DMA_IFCR_CGIF4;
    DMA1_Channel4->CPAR = HTFP_DMA_ADDR(&USART1->DR);
    DMA1_Channel4->CMAR = HTFP_DMA_ADDR(&g_tx[tail]);
    DMA1_Channel4->CNDTR = n;
    DMA1_Channel4->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
  }
  __set_PRIMASK(primask);
}

void DMA1_Channel4_IRQHandler(void)
{
  const uint32_t isr = DMA1->ISR;
  DMA1->IFCR = DMA_IFCR_CGIF4;
  if (isr & (DMA_ISR_TCIF4 | DMA_ISR_TEIF4)) {
    DMA1_Channel4->CCR &= ~DMA_CCR_EN;
    g_tx_tail += g_tx_inflight; /* a transfer error drops the chunk */
    g_tx_inflight = 0u;
    tx_kick();
  }
}

static void tx_drain(void)
{
  const uint32_t start = HAL_GetTick();
  while ((g_tx_head != g_tx_tail || g_tx_inflight) && HAL_GetTick() - start < 2000u) {}
  while (!(USART1->SR & USART_SR_TC) && HAL_GetTick() - start < 2000u) {}
}

void htfp_uart_init(uint32_t baud)
{
  tx_drain();
  CLEAR_BIT(USART1->CR1, USART_CR1_RXNEIE);
  huart1.Init.BaudRate = baud;
  (void)HAL_UART_Init(&huart1); /* MSP (pins, clock, NVIC) runs only the first time */
  g_baud = baud;
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  SET_BIT(USART1->CR3, USART_CR3_DMAT);
  (void)USART1->SR;
  (void)USART1->DR;
  SET_BIT(USART1->CR1, USART_CR1_RXNEIE);
}

uint32_t htfp_uart_baud(void) { return g_baud; }

void htfp_uart_irq(void)
{
  const uint32_t sr = USART1->SR;
  if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
    const uint8_t b = (uint8_t)USART1->DR; /* also clears ORE/FE/NE after the SR read */
    if (sr & USART_SR_ORE) g_rx_overruns++;
    if (sr & USART_SR_RXNE) {
      const uint32_t head = g_rx_head;
      if (head - g_rx_tail < RX_RING) {
        g_rx[head % RX_RING] = b;
        g_rx_t[head % RX_RING] = (uint32_t)htfp_now_us();
        g_rx_head = head + 1u;
      } else {
        g_rx_overruns++;
      }
    }
  }
}

bool htfp_uart_pop(uint8_t *byte, uint64_t *rx_us)
{
  const uint32_t tail = g_rx_tail;
  if (tail == g_rx_head) return false;
  *byte = g_rx[tail % RX_RING];
  if (rx_us) {
    const uint64_t now = htfp_now_us();
    *rx_us = now - (uint32_t)((uint32_t)now - g_rx_t[tail % RX_RING]);
  }
  g_rx_tail = tail + 1u;
  return true;
}

uint32_t htfp_uart_rx_overruns(void) { return g_rx_overruns; }

size_t htfp_uart_tx_free(void)
{
  return TX_RING - (g_tx_head - g_tx_tail);
}

bool htfp_uart_write(const uint8_t *data, size_t len)
{
  if (len == 0u) return true;
  if (len > htfp_uart_tx_free()) return false;
  uint32_t head = g_tx_head;
  for (size_t i = 0; i < len; ++i) g_tx[(head + i) % TX_RING] = data[i];
  g_tx_head = head + (uint32_t)len;
  tx_kick();
  return true;
}

/* ---- blocking modem I/O for the boot-time SiK check ---- */
static void io_write(void *ctx, const uint8_t *data, size_t len)
{
  (void)ctx;
  while (len) {
    size_t n = len > 64u ? 64u : len;
    while (htfp_uart_tx_free() < n) {}
    (void)htfp_uart_write(data, n);
    data += n;
    len -= n;
  }
  tx_drain();
}

static int io_read(void *ctx, uint32_t timeout_ms)
{
  (void)ctx;
  const uint32_t start = HAL_GetTick();
  uint8_t b;
  do {
    if (htfp_uart_pop(&b, NULL)) return b;
  } while (HAL_GetTick() - start < timeout_ms);
  return -1;
}

static void io_set_baud(void *ctx, uint32_t baud)
{
  (void)ctx;
  htfp_uart_init(baud);
}

static void io_delay(void *ctx, uint32_t ms)
{
  (void)ctx;
  HAL_Delay(ms);
}

static void io_flush(void *ctx)
{
  (void)ctx;
  g_rx_tail = g_rx_head;
}

static uint32_t io_now_ms(void *ctx)
{
  (void)ctx;
  return HAL_GetTick();
}

static const rfd_io_t g_modem_io = {NULL, io_write, io_read, io_set_baud, io_delay, io_flush, io_now_ms};

const rfd_io_t *htfp_uart_modem_io(void) { return &g_modem_io; }
