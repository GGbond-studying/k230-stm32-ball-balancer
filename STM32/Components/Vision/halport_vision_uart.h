#ifndef HALPORT_VISION_UART_H
#define HALPORT_VISION_UART_H

/* L1 HAL Port: UART5 RX interrupt transport for K230 telemetry. */

#include <stdbool.h>
#include <stdint.h>

void HalportVisionUart_Init(void);
void HalportVisionUart_Reset(void);
/* Queue one raw byte from an already-owned UART RX ISR. Does not rearm any UART. */
void HalportVisionUart_PushByteFromISR(uint8_t byte);
void HalportVisionUart_OnRxByteFromISR(void);
void HalportVisionUart_OnErrorFromISR(void);
void HalportVisionUart_EnsureArmed(void);
bool HalportVisionUart_ReadByte(uint8_t *byte);
bool HalportVisionUart_TakeOverflow(void);
uint32_t HalportVisionUart_GetErrorCount(void);
uint32_t HalportVisionUart_GetReceivedByteCount(void);
uint32_t HalportVisionUart_GetDroppedByteCount(void);

#endif
