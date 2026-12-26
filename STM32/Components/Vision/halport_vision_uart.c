#include "halport_vision_uart.h"

#include "usart.h"

#define HALPORT_VISION_UART_FIFO_SIZE 256U

static uint8_t rx_uart_byte;
static volatile uint8_t rx_fifo[HALPORT_VISION_UART_FIFO_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_overflow;
static volatile uint32_t error_count;
static volatile uint32_t received_byte_count;
static volatile uint32_t dropped_byte_count;

static uint16_t HalportVisionUart_NextIndex(uint16_t index)
{
    ++index;
    return (index >= HALPORT_VISION_UART_FIFO_SIZE) ? 0U : index;
}

static void HalportVisionUart_PushByte(uint8_t byte)
{
    uint16_t next_index = HalportVisionUart_NextIndex(rx_head);

    if (next_index == rx_tail)
    {
        rx_overflow = true;
        ++dropped_byte_count;
    }
    else
    {
        rx_fifo[rx_head] = byte;
        rx_head = next_index;
    }
}

static void HalportVisionUart_ArmRx(void)
{
    if (HAL_UART_Receive_IT(&huart5, &rx_uart_byte, 1U) != HAL_OK)
    {
        ++error_count;
    }
}

void HalportVisionUart_Init(void)
{
    HalportVisionUart_Reset();
    HalportVisionUart_ArmRx();
}

void HalportVisionUart_Reset(void)
{
    __disable_irq();
    rx_head = 0U;
    rx_tail = 0U;
    rx_overflow = false;
    error_count = 0U;
    received_byte_count = 0U;
    dropped_byte_count = 0U;
    __enable_irq();
}

void HalportVisionUart_OnRxByteFromISR(void)
{
    HalportVisionUart_PushByteFromISR(rx_uart_byte);
    HalportVisionUart_ArmRx();
}

void HalportVisionUart_PushByteFromISR(uint8_t byte)
{
    ++received_byte_count;
    HalportVisionUart_PushByte(byte);
}

void HalportVisionUart_OnErrorFromISR(void)
{
    ++error_count;
    (void)huart5.Instance->SR;
    (void)huart5.Instance->DR;
    (void)HAL_UART_AbortReceive(&huart5);
    __HAL_UNLOCK(&huart5);
    HalportVisionUart_ArmRx();
}

void HalportVisionUart_EnsureArmed(void)
{
    __disable_irq();
    if (huart5.RxState == HAL_UART_STATE_READY)
    {
        (void)huart5.Instance->SR;
        (void)huart5.Instance->DR;
        __HAL_UNLOCK(&huart5);
        HalportVisionUart_ArmRx();
    }
    __enable_irq();
}

bool HalportVisionUart_ReadByte(uint8_t *byte)
{
    if (byte == 0 || rx_tail == rx_head)
    {
        return false;
    }

    *byte = rx_fifo[rx_tail];
    rx_tail = HalportVisionUart_NextIndex(rx_tail);
    return true;
}

bool HalportVisionUart_TakeOverflow(void)
{
    bool overflow;

    __disable_irq();
    overflow = rx_overflow;
    rx_overflow = false;
    __enable_irq();
    return overflow;
}

uint32_t HalportVisionUart_GetErrorCount(void)
{
    return error_count;
}

uint32_t HalportVisionUart_GetReceivedByteCount(void)
{
    return received_byte_count;
}

uint32_t HalportVisionUart_GetDroppedByteCount(void)
{
    return dropped_byte_count;
}
