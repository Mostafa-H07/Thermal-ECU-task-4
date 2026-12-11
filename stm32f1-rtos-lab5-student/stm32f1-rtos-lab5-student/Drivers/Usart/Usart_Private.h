#ifndef USART_PRIVATE_H
#define USART_PRIVATE_H

#include "stm32f1xx.h"

/* Lab 5: 115200 baud. From the 8 MHz HSI, BRR = 69 gives 115942 baud
 * (+0.64 %), well inside the UART tolerance. */
#define USART1_BAUD_RATE 115200UL
#define USART1_TX_PIN    9U
#define USART1_RX_PIN    10U
#define USART1_RECEIVE_ERROR_FLAGS (USART_SR_PE | USART_SR_FE | USART_SR_NE)

#endif
