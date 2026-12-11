#ifndef USART_H
#define USART_H

#include "Std_Types.h"

#define Tx_OK  0U
#define Tx_NOK 1U

/* Call Rcc_Init first. USART1 uses PA9 TX / PA10 RX, 115200 baud, 8N1.
 * Reception starts in polling mode; interrupt reception is optional. */
void Usart1_Init(void);

/* Called in USART1_IRQHandler. Error is TRUE if this byte/stream is damaged.
 * Use only ISR-safe operations in the callback. Create its buffer/queue first.
 * A callback using FreeRTOS FromISR APIs needs a permitted NVIC priority. */
typedef void (*Usart1_RxCallback)(uint8 Byte, boolean Error);
void Usart1_EnableRxInterrupt(Usart1_RxCallback Callback, uint8 Priority);

/* Returns Tx_NOK if TXE is not ready; Tx_OK after the byte has left the pin. */
uint8 Usart1_TransmitByte(uint8 Byte);
void Usart1_TransmitString(const char *Str);

/* Polling only: do not use together with interrupt reception.
 * Keep the section-8 spelling for compatibility. */
uint8 Usart1_RecieveByte(void);

#endif
