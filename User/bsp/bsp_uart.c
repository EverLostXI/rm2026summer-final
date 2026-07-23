#include "bsp_uart.h"
#include "usart.h"
#include <string.h>


static volatile uint8_t uart_tx_busy = 0u;
static uint8_t uart_rx_data[UART_RX_MAX_LEN];
static uint8_t uart_tx_data[UART_TX_MAX_LEN];


HAL_StatusTypeDef UART_SendByte(uint8_t data)
{
    if(uart_tx_busy)
    {
        return HAL_BUSY;
    }

    uart_tx_data[0] = data;
    uart_tx_busy = 1u;

    if(HAL_UART_Transmit_DMA(&huart6, uart_tx_data, 1u) != HAL_OK)
    {
        uart_tx_busy = 0u;
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef UART_SendData(const uint8_t *data, uint16_t len)
{
    if((data == NULL) || (len == 0u) || (len > UART_TX_MAX_LEN))
    {
        return HAL_ERROR;
    }

    if(uart_tx_busy)
    {
        return HAL_BUSY;
    }

    memcpy(uart_tx_data, data, len);
    uart_tx_busy = 1u;

    if(HAL_UART_Transmit_DMA(&huart6, uart_tx_data, len) != HAL_OK)
    {
        uart_tx_busy = 0u;
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef UART_SendString(const char *str)
{
    uint16_t len;

    if(str == NULL)
    {
        return HAL_ERROR;
    }

    len = (uint16_t)strlen(str);

    if((len == 0u) || (len > UART_TX_MAX_LEN))
    {
        return HAL_ERROR;
    }

    if(uart_tx_busy)
    {
        return HAL_BUSY;
    }

    memcpy(uart_tx_data, str, len);
    uart_tx_busy = 1u;

    if(HAL_UART_Transmit_DMA(&huart6, uart_tx_data, len) != HAL_OK)
    {
        uart_tx_busy = 0u;
        return HAL_ERROR;
    }

    return HAL_OK;
}

__weak void UART_RxCallback(uint8_t *data, uint16_t len)
{
    (void)data;
    (void)len;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->Instance == USART6)
    {
        UART_RxCallback(uart_rx_data, Size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart6, uart_rx_data, UART_RX_MAX_LEN);
        __HAL_DMA_DISABLE_IT(huart6.hdmarx, DMA_IT_HT);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART6)
    {
        uart_tx_busy = 0u;
    }
}

void UART_Init(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, uart_rx_data, UART_RX_MAX_LEN);
    __HAL_DMA_DISABLE_IT(huart6.hdmarx, DMA_IT_HT);
}