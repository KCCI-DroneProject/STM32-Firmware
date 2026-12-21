#include "KUsb.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

/* 태스크가 읽기 전까지 쌓아둘 수 있는 수신 바이트 수. 넘치면 버린다. */
#define K_USB_RX_QUEUE_SIZE  128
#define K_USB_TX_BUFFER_SIZE 128
#define K_USB_TX_TIMEOUT_MS  100

/* CubeMX가 접근 함수를 만들지 않아 직접 참조한다. */
extern USBD_HandleTypeDef hUsbDeviceFS;

static osMessageQueueId_t rxQueue = NULL;
static StaticQueue_t rxQueueControlBlock;
static uint8_t rxQueueStorage[K_USB_RX_QUEUE_SIZE];
/* 전송은 함수가 끝난 뒤에도 인터럽트에서 이어지므로 호출한 쪽의 버퍼를 복사해 둔다. */
static uint8_t txBuffer[K_USB_TX_BUFFER_SIZE];
static volatile bool isPortOpen = false;

static bool KUsb_IsTransmitting(void)
{
    const USBD_CDC_HandleTypeDef *const cdc = hUsbDeviceFS.pClassData;
    if (cdc == NULL)
    {
        return false;
    }
    return cdc->TxState != 0U;
}

void KUsb_Init(void)
{
    const osMessageQueueAttr_t queueAttributes = {
        .name = "usbRxQueue",
        .cb_mem = &rxQueueControlBlock,
        .cb_size = sizeof(rxQueueControlBlock),
        .mq_mem = rxQueueStorage,
        .mq_size = sizeof(rxQueueStorage),
    };
    rxQueue = osMessageQueueNew(K_USB_RX_QUEUE_SIZE, sizeof(uint8_t), &queueAttributes);
    MX_USB_DEVICE_Init();
}

bool KUsb_IsOpen(void)
{
    /* 케이블을 뽑으면 DTR 해제 신호가 오지 않으므로 연결 상태도 함께 확인한다. */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
    {
        return false;
    }
    return isPortOpen;
}

bool KUsb_Read(uint8_t *data)
{
    const osStatus_t status = osMessageQueueGet(rxQueue, data, NULL, 0);
    return status == osOK;
}

bool KUsb_Write(const uint8_t *data, uint16_t size)
{
    if (size > K_USB_TX_BUFFER_SIZE)
    {
        return false;
    }

    const uint32_t startTick = HAL_GetTick();
    while (KUsb_IsTransmitting())
    {
        if (HAL_GetTick() - startTick >= K_USB_TX_TIMEOUT_MS)
        {
            return false;
        }
        osDelay(1);
    }

    if (!KUsb_IsOpen())
    {
        return false;
    }
    memcpy(txBuffer, data, size);
    const uint8_t status = CDC_Transmit_FS(txBuffer, size);
    return status == USBD_OK;
}

void KUsb_OnReceive(const uint8_t *data, uint32_t size)
{
    for (uint32_t i = 0; i < size; ++i)
    {
        osMessageQueuePut(rxQueue, &data[i], 0, 0);
    }
}

void KUsb_OnPortOpen(bool open)
{
    isPortOpen = open;
}
