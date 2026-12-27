#include "KCmd.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"

#define K_UART5_RX_SIZE 64
#define K_UART5_TX_TIMEOUT_MS 20

static uint8_t rxByte;
static char rxBuffer[K_UART5_RX_SIZE];
static volatile uint16_t rxCount;
static volatile bool echoEnabled;
static volatile bool dataLost;

static bool KUart5Cmd_StartRx(void)
{
    if (huart5.RxState == HAL_UART_STATE_BUSY_RX)
    {
        return true;
    }

    // 수신 시작 전에 들어온 데이터와 오버런을 지운다.
    __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_OREFLAG(&huart5);
    return HAL_UART_Receive_IT(&huart5, &rxByte, 1) == HAL_OK;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart5)
    {
        return;
    }

    if (echoEnabled)
    {
        // ISR에서는 송신 레지스터가 비어 있을 때만 한 바이트를 쓴다.
        if (__HAL_UART_GET_FLAG(huart, UART_FLAG_TXE))
        {
            huart->Instance->TDR = rxByte;
        }
        else
        {
            dataLost = true;
        }
    }
    else if (rxCount < sizeof(rxBuffer))
    {
        rxBuffer[rxCount++] = (char)rxByte;
    }
    else
    {
        dataLost = true;
    }

    if (HAL_UART_Receive_IT(huart, &rxByte, 1) != HAL_OK)
    {
        dataLost = true;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart5)
    {
        dataLost = true;
        (void)KUart5Cmd_StartRx();
    }
}

K_COMMAND_GROUP(uart5, "UART5 test (115200 8N1)")

K_RELEASE_COMMAND(uart5, tx, "<text>", "send text without newline")
{
    if (*args == '\0')
    {
        return false;
    }
    if (echoEnabled)
    {
        KCmd_Printf("Run uart5 echo off first\r\n");
        return true;
    }

    const uint16_t length = (uint16_t)strlen(args);
    const HAL_StatusTypeDef status = HAL_UART_Transmit(&huart5, (const uint8_t *)args, length, K_UART5_TX_TIMEOUT_MS);
    KCmd_Printf("UART5 TX %s\r\n", status == HAL_OK ? "OK" : "failed");
    return true;
}

K_RELEASE_COMMAND(uart5, rx, "", "start capture or stop and read text (64 bytes)")
{
    if (*args != '\0')
    {
        return false;
    }
    if (echoEnabled)
    {
        KCmd_Printf("Run uart5 echo off first\r\n");
        return true;
    }

    char text[K_UART5_RX_SIZE + 1];
    taskENTER_CRITICAL();
    const bool stopping = huart5.RxState == HAL_UART_STATE_BUSY_RX;
    const bool ok = stopping ? HAL_UART_AbortReceive(&huart5) == HAL_OK : KUart5Cmd_StartRx();
    const uint16_t count = rxCount;
    memcpy(text, rxBuffer, count);
    rxCount = 0;
    const bool lost = dataLost;
    dataLost = false;
    taskEXIT_CRITICAL();

    text[count] = '\0';
    const char *const state = stopping ? "stopped" : "active";
    KCmd_Printf("UART5 RX %s (%u bytes): %s\r\n", ok ? state : "failed", (unsigned)count, text);
    if (lost)
    {
        KCmd_Printf("UART5 data lost\r\n");
    }
    return true;
}

K_RELEASE_COMMAND(uart5, echo, "on|off", "echo received bytes back to UART5")
{
    const bool enable = strcasecmp(args, "on") == 0;
    if (!enable && strcasecmp(args, "off") != 0)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (!echoEnabled && huart5.RxState == HAL_UART_STATE_BUSY_RX)
    {
        taskEXIT_CRITICAL();
        KCmd_Printf("Run uart5 rx to stop capture first\r\n");
        return true;
    }
    const bool ok = enable ? KUart5Cmd_StartRx() : HAL_UART_AbortReceive(&huart5) == HAL_OK;
    echoEnabled = enable && ok;
    const bool lost = dataLost;
    dataLost = false;
    taskEXIT_CRITICAL();
    const char *const state = enable ? "on" : "off";
    KCmd_Printf("UART5 echo %s\r\n", ok ? state : "failed");
    if (lost)
    {
        KCmd_Printf("UART5 data lost\r\n");
    }
    return true;
}
