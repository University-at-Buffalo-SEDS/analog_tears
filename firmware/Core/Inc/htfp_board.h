/* HTFP board drivers: microsecond clock and the radio UART (USART1). */
#ifndef HTFP_BOARD_H
#define HTFP_BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rfd_sik.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 64-bit microseconds since boot (DWT cycle counter, extended in software;
 * must be read at least once a minute, which the main loop does). */
void htfp_time_init(void);
uint64_t htfp_now_us(void);

/* USART1 to the radio: RX by interrupt into a ring with a timestamp per byte,
 * TX by DMA from a ring. */
void htfp_uart_init(uint32_t baud);
uint32_t htfp_uart_baud(void);
/* Queue bytes for TX; all or nothing. False if the ring has no room. */
bool htfp_uart_write(const uint8_t *data, size_t len);
size_t htfp_uart_tx_free(void);
/* Next received byte and the board time it arrived. */
bool htfp_uart_pop(uint8_t *byte, uint64_t *rx_us);
uint32_t htfp_uart_rx_overruns(void);
/* The rfd_io_t the modem check uses (blocking). */
const rfd_io_t *htfp_uart_modem_io(void);

/* Called from USART1_IRQHandler before the HAL handler; the HAL is not used
 * for USART1 interrupts. */
void htfp_uart_irq(void);

#ifdef __cplusplus
}
#endif
#endif
