#include "test_console.h"
#include "usart.h"
#include <string.h>

/* RX is interrupt-produced. TX storage stays immutable until completion. */
#define RX_SIZE 128U
#define TX_SIZE 2048U
static uint8_t rxByte, rx[RX_SIZE], tx[TX_SIZE];
static volatile unsigned rxHead, rxTail;
static unsigned txHead, txTail, sending;
static volatile bool rxFailed, txComplete;

void Console_Init(void)
{
    rxFailed = HAL_UART_Receive_IT(&huart3, &rxByte, 1) != HAL_OK;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart3) return;
    unsigned next = (rxHead + 1U) % RX_SIZE;
    if (next == rxTail) {
        rxFailed = true;
    } else {
        rx[rxHead] = rxByte;
        __DMB();
        rxHead = next;
    }
    if (HAL_UART_Receive_IT(uart, &rxByte, 1) != HAL_OK) rxFailed = true;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) rxFailed = true;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) txComplete = true;
}

void Console_FlushInput(void)
{
    rxTail = rxHead;
}

bool Console_Read(uint8_t *byte)
{
    if (rxTail == rxHead) return false;
    __DMB();
    *byte = rx[rxTail];
    __DMB();
    rxTail = (rxTail + 1U) % RX_SIZE;
    return true;
}

void Console_Write(const char *line)
{
    size_t n = strlen(line);
    if (n > (txTail + TX_SIZE - txHead - 1U) % TX_SIZE) return;
    for (size_t i = 0; i < n; i++) {
        tx[txHead] = (uint8_t)line[i];
        txHead = (txHead + 1U) % TX_SIZE;
    }
}

bool Console_Service(void)
{
    bool ok = true;
    if (rxFailed) {
        rxFailed = false;
        Console_FlushInput();
        if (huart3.RxState == HAL_UART_STATE_READY &&
            HAL_UART_Receive_IT(&huart3, &rxByte, 1) != HAL_OK) rxFailed = true;
        ok = false;
    }
    if (txComplete) {
        txComplete = false;
        txTail = (txTail + sending) % TX_SIZE;
        sending = 0;
    }
    if (!sending && txHead != txTail) {
        sending = txHead > txTail ? txHead - txTail : TX_SIZE - txTail;
        if (HAL_UART_Transmit_IT(&huart3, &tx[txTail], (uint16_t)sending) != HAL_OK) {
            sending = 0;
            ok = false;
        }
    }
    return ok;
}
