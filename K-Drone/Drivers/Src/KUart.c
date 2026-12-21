#include "KUart.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* 태스크가 읽기 전까지 쌓아둘 수 있는 수신 바이트 수. 넘치면 버린다. */
#define K_UART_RX_QUEUE_SIZE 64
/* 115200bps에서 128바이트를 보내는 데 약 11ms가 걸린다. */
#define K_UART_TX_TIMEOUT_MS 100

/* shortcut: UART 하나(CLI)만 지원한다, ESP32(USART6) 수신을 추가할 때 포트별 상태로 나눈다. */
static UART_HandleTypeDef *uart = NULL;
static osMessageQueueId_t rxQueue = NULL;
static StaticQueue_t rxQueueControlBlock;
static uint8_t rxQueueStorage[K_UART_RX_QUEUE_SIZE];
/* HAL_UART_Receive_IT가 1바이트씩 채우는 버퍼. ISR만 쓴다. */
static uint8_t rxByte;

static bool KUart_StartReceive(void)
{
    const HAL_StatusTypeDef status = HAL_UART_Receive_IT(uart, &rxByte, 1);
    return status == HAL_OK;
}

bool KUart_Init(UART_HandleTypeDef *huart)
{
    const osMessageQueueAttr_t queueAttributes = {
        .name = "uartRxQueue",
        .cb_mem = &rxQueueControlBlock,
        .cb_size = sizeof(rxQueueControlBlock),
        .mq_mem = rxQueueStorage,
        .mq_size = sizeof(rxQueueStorage),
    };
    rxQueue = osMessageQueueNew(K_UART_RX_QUEUE_SIZE, sizeof(uint8_t), &queueAttributes);
    if (rxQueue == NULL)
    {
        return false;
    }

    /* 큐가 준비된 뒤에 연결해야 콜백이 NULL 큐에 넣지 않는다. */
    uart = huart;
    const bool started = KUart_StartReceive();
    return started;
}

bool KUart_Read(uint8_t *data)
{
    const osStatus_t status = osMessageQueueGet(rxQueue, data, NULL, 0);
    return status == osOK;
}

bool KUart_Write(const uint8_t *data, uint16_t size)
{
    if (uart == NULL)
    {
        return false;
    }

    const HAL_StatusTypeDef status = HAL_UART_Transmit(uart, data, size, K_UART_TX_TIMEOUT_MS);
    return status == HAL_OK;
}

/* HAL 콜백은 프로젝트에 하나만 정의할 수 있으므로 모든 UART 콜백은 여기서 처리한다. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != uart)
    {
        return;
    }
    /* 큐가 가득 차면 timeout 0이라 바로 실패하고 그 바이트는 버린다. */
    osMessageQueuePut(rxQueue, &rxByte, 0, 0);
    KUart_StartReceive();
}

/* 오버런 등 오류가 나면 HAL이 수신을 멈추므로 다시 시작한다. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != uart)
    {
        return;
    }
    KUart_StartReceive();
}
