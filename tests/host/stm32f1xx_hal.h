/* Host stand-in for the STM32F1 HAL: only what the HTFP firmware uses.
 * Registers are plain structs; tests/host/board_sim.c drives them in
 * simulated time (see the sim_* hooks at the end). */
#ifndef HOST_STM32F1XX_HAL_H
#define HOST_STM32F1XX_HAL_H

#include <stddef.h>
#include <stdint.h>

#define __IO volatile

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;
#define SET_BIT(REG, BIT) ((REG) |= (BIT))
#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))

/* ---- core ---- */
typedef enum {
  EXTI15_10_IRQn = 40,
  DMA1_Channel4_IRQn = 14,
  USART1_IRQn = 37,
} IRQn_Type;

extern uint32_t SystemCoreClock;
typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
typedef struct { volatile uint32_t CTRL; volatile uint32_t CYCCNT; } DWT_Type;
extern CoreDebug_Type host_coredebug;
extern DWT_Type host_dwt;
#define CoreDebug (&host_coredebug)
#define DWT (&host_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
#define DWT_CTRL_CYCCNTENA_Msk 1u

extern uint32_t host_primask;
static inline uint32_t __get_PRIMASK(void) { return host_primask; }
static inline void __set_PRIMASK(uint32_t v) { host_primask = v; }
static inline void __disable_irq(void) { host_primask = 1u; }
static inline void __enable_irq(void) { host_primask = 0u; }

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t pre, uint32_t sub);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);
void HAL_NVIC_DisableIRQ(IRQn_Type irq);
#define __HAL_RCC_DMA1_CLK_ENABLE() do {} while (0)

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

/* ---- GPIO ---- */
typedef struct { int port; } GPIO_TypeDef;
extern GPIO_TypeDef host_gpio[3];
#define GPIOA (&host_gpio[0])
#define GPIOB (&host_gpio[1])
#define GPIOC (&host_gpio[2])
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
#define GPIO_PIN_3 ((uint16_t)0x0008)
#define GPIO_PIN_4 ((uint16_t)0x0010)
#define GPIO_PIN_13 ((uint16_t)0x2000)
#define GPIO_PIN_14 ((uint16_t)0x4000)
#define GPIO_PIN_15 ((uint16_t)0x8000)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void host_exti_clear(uint16_t pin);
#define __HAL_GPIO_EXTI_CLEAR_IT(pin) host_exti_clear(pin)

/* ---- ADC ---- */
#define ADC_SCAN_ENABLE 1u
#define ADC_SCAN_DISABLE 0u
#define ADC_CHANNEL_0 0u
#define ADC_CHANNEL_3 3u
#define ADC_CHANNEL_TEMPSENSOR 16u
#define ADC_CHANNEL_VREFINT 17u
#define ADC_REGULAR_RANK_1 1u
#define ADC_REGULAR_RANK_2 2u
#define ADC_REGULAR_RANK_3 3u
#define ADC_SAMPLETIME_1CYCLE_5 0u
#define ADC_SAMPLETIME_55CYCLES_5 5u
#define ADC_SAMPLETIME_239CYCLES_5 7u
typedef struct {
  uint32_t ScanConvMode;
  FunctionalState ContinuousConvMode;
  uint32_t NbrOfConversion;
} ADC_InitTypeDef;
typedef struct {
  int instance; /* 1 or 2 */
  ADC_InitTypeDef Init;
} ADC_HandleTypeDef;
typedef struct { uint32_t Channel; uint32_t Rank; uint32_t SamplingTime; } ADC_ChannelConfTypeDef;
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *data, uint32_t len);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *h);

/* ---- SPI ---- */
typedef struct { int instance; } SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h, uint8_t *data, uint16_t len, uint32_t timeout);
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *h, uint8_t *data, uint16_t len, uint32_t timeout);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t len,
                                          uint32_t timeout);

/* ---- USART1 and DMA1 channel 4 ---- */
typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3; } USART_TypeDef;
extern USART_TypeDef host_usart1;
#define USART1 (&host_usart1)
#define USART_SR_ORE (1u << 3)
#define USART_SR_NE (1u << 2)
#define USART_SR_FE (1u << 1)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TC (1u << 6)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR3_DMAT (1u << 7)
typedef struct { uint32_t BaudRate; } UART_InitTypeDef;
typedef struct { USART_TypeDef *Instance; UART_InitTypeDef Init; } UART_HandleTypeDef;
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h);

typedef struct { volatile uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { volatile uint32_t CCR, CNDTR; volatile uintptr_t CPAR, CMAR; } DMA_Channel_TypeDef;
extern DMA_TypeDef host_dma1;
extern DMA_Channel_TypeDef host_dma1_ch4;
#define DMA1 (&host_dma1)
#define DMA1_Channel4 (&host_dma1_ch4)
#define DMA_CCR_EN (1u << 0)
#define DMA_CCR_TCIE (1u << 1)
#define DMA_CCR_TEIE (1u << 3)
#define DMA_CCR_DIR (1u << 4)
#define DMA_CCR_MINC (1u << 7)
#define DMA_ISR_TCIF4 (1u << 13)
#define DMA_ISR_TEIF4 (1u << 15)
#define DMA_IFCR_CGIF4 (1u << 12)
#define HTFP_DMA_ADDR(p) ((uintptr_t)(p))

#endif
