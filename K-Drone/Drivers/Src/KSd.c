#include "KSd.h"

#include "FreeRTOS.h"
#include "KDefine.h"
#include "fatfs.h"
#include "queue.h"
#include "sdmmc.h"
#include "task.h"

static const TickType_t timeoutTicks = pdMS_TO_TICKS(K_SD_TIMEOUT_MS);
static uint8_t sdBuffer[K_SD_BLOCK_SIZE * K_SD_BUFFER_BLOCKS] __attribute__((section(".sd_dma"), aligned(32)));
static TaskHandle_t owner;
static QueueHandle_t completionQueue;
static volatile bool active;
static volatile bool eventOverflow;
static bool faulted;

static bool KSd_InTask(void)
{
    const bool inTask = __get_IPSR() == 0U && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    return inTask;
}

static DSTATUS KSd_Status(const BYTE lun)
{
    if (lun != 0U || !KSd_InTask() || owner != xTaskGetCurrentTaskHandle() || faulted)
    {
        return STA_NOINIT;
    }
    return 0;
}

static bool KSd_WaitReady(const TickType_t start)
{
    while (xTaskGetTickCount() - start < timeoutTicks)
    {
        const HAL_SD_CardStateTypeDef state = HAL_SD_GetCardState(&hsd1);
        if (HAL_SD_GetError(&hsd1) != HAL_SD_ERROR_NONE)
        {
            return false;
        }
        if (state == HAL_SD_CARD_TRANSFER)
        {
            const TickType_t elapsed = xTaskGetTickCount() - start;
            return elapsed < timeoutTicks;
        }
        vTaskDelay(1);
    }
    return false;
}

static DSTATUS KSd_Initialize(const BYTE lun)
{
    static StaticQueue_t queueControl;
    static uint8_t queueStorage[sizeof(KSdEvent)];

    if (lun != 0U || !KSd_InTask())
    {
        return STA_NOINIT;
    }

    // 최초 마운트 태스크만 버퍼와 SDMMC1을 사용한다.
    taskENTER_CRITICAL();
    if (owner != NULL)
    {
        taskEXIT_CRITICAL();
        const DSTATUS status = KSd_Status(lun);
        return status;
    }
    owner = xTaskGetCurrentTaskHandle();
    taskEXIT_CRITICAL();

    // 부팅 시 MX_SDMMC1_SD_Init()에서 초기화한 카드를 그대로 사용한다.
    if (HAL_SD_GetState(&hsd1) != HAL_SD_STATE_READY || hsd1.SdCard.LogBlockSize != K_SD_BLOCK_SIZE ||
        hsd1.SdCard.LogBlockNbr == 0U || !KSd_WaitReady(xTaskGetTickCount()))
    {
        faulted = true;
        return STA_NOINIT;
    }

    completionQueue = xQueueCreateStatic(1, sizeof(KSdEvent), queueStorage, &queueControl);
    faulted = completionQueue == NULL;
    const DSTATUS status = KSd_Status(lun);
    return status;
}

static void KSd_Fail(void)
{
    // HAL_SD_Abort()의 기본 대기 한도는 UINT32_MAX ms다. 재부팅까지 SDMMC1만 정지한다.
    HAL_NVIC_DisableIRQ(SDMMC1_IRQn);
    active = false;
    faulted = true;
    __HAL_RCC_SDMMC1_FORCE_RESET();
    __DSB();
    HAL_NVIC_ClearPendingIRQ(SDMMC1_IRQn);
    xQueueReset(completionQueue);
}

static void KSd_NotifyFromISR(const KSdEvent event)
{
    if (!active)
    {
        return;
    }

    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(completionQueue, &event, &wake) != pdPASS)
    {
        // 다중 블록 정지 오류 직후 완료 콜백도 올 수 있다. 첫 결과를 덮어쓰지 않는다.
        eventOverflow = true;
    }
    portYIELD_FROM_ISR(wake);
}

static bool KSd_RunDma(const KSdEvent direction, const DWORD sector, const UINT blocks, const TickType_t start)
{
    eventOverflow = false;
    active = true;
    __DSB();
    const uint8_t result = direction == K_SD_READ ? BSP_SD_ReadBlocks_DMA((uint32_t *)sdBuffer, sector, blocks)
                                                 : BSP_SD_WriteBlocks_DMA((uint32_t *)sdBuffer, sector, blocks);
    const TickType_t elapsed = xTaskGetTickCount() - start;
    KSdEvent event;
    const bool received = result == MSD_OK && elapsed < timeoutTicks &&
                          xQueueReceive(completionQueue, &event, timeoutTicks - elapsed) == pdPASS;
    active = false;

    if (!received || eventOverflow || event != direction || HAL_SD_GetError(&hsd1) != HAL_SD_ERROR_NONE ||
        HAL_SD_GetState(&hsd1) != HAL_SD_STATE_READY || hsd1.Instance->IDMACTRL != SDMMC_DISABLE_IDMA)
    {
        return false;
    }
    const bool ready = KSd_WaitReady(start);
    return ready;
}

static DRESULT KSd_Transfer(const BYTE lun, BYTE *destination, const BYTE *source, DWORD sector, UINT count)
{
    if (lun != 0U || (destination == NULL && source == NULL) || count == 0U)
    {
        return RES_PARERR;
    }
    if (KSd_Status(lun) != 0U)
    {
        return RES_NOTRDY;
    }
    const DWORD capacity = hsd1.SdCard.LogBlockNbr;
    if (sector >= capacity || count > capacity - sector)
    {
        return RES_PARERR;
    }

    const KSdEvent direction = source == NULL ? K_SD_READ : K_SD_WRITE;
    const bool cacheEnabled = (SCB->CCR & SCB_CCR_DC_Msk) != 0U;
    while (count > 0U)
    {
        const TickType_t start = xTaskGetTickCount();
        const UINT blocks = count < K_SD_BUFFER_BLOCKS ? count : K_SD_BUFFER_BLOCKS;
        const UINT bytes = blocks * K_SD_BLOCK_SIZE;
        if (!KSd_WaitReady(start))
        {
            KSd_Fail();
            return RES_ERROR;
        }

        if (direction == K_SD_WRITE)
        {
            memcpy(sdBuffer, source, bytes);
            if (cacheEnabled)
            {
                SCB_CleanDCache_by_Addr((uint32_t *)sdBuffer, bytes);
            }
            source += bytes;
        }
        else if (cacheEnabled)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)sdBuffer, bytes);
        }

        if (!KSd_RunDma(direction, sector, blocks, start))
        {
            KSd_Fail();
            return RES_ERROR;
        }

        if (direction == K_SD_READ)
        {
            __DSB();
            if (cacheEnabled)
            {
                SCB_InvalidateDCache_by_Addr((uint32_t *)sdBuffer, bytes);
            }
            memcpy(destination, sdBuffer, bytes);
            destination += bytes;
        }
        sector += blocks;
        count -= blocks;
    }
    return RES_OK;
}

static DRESULT KSd_Read(const BYTE lun, BYTE *buffer, const DWORD sector, const UINT count)
{
    const DRESULT result = KSd_Transfer(lun, buffer, NULL, sector, count);
    return result;
}

static DRESULT KSd_Write(const BYTE lun, const BYTE *buffer, const DWORD sector, const UINT count)
{
    const DRESULT result = KSd_Transfer(lun, NULL, buffer, sector, count);
    return result;
}

static DRESULT KSd_Ioctl(const BYTE lun, const BYTE command, void *buffer)
{
    if (lun != 0U || (command != CTRL_SYNC && buffer == NULL))
    {
        return RES_PARERR;
    }
    if (KSd_Status(lun) != 0U)
    {
        return RES_NOTRDY;
    }

    const WORD sectorSize = K_SD_BLOCK_SIZE;
    const DWORD sectorCount = hsd1.SdCard.LogBlockNbr;
    const DWORD eraseBlocks = 1U; // 소거 단위가 알려지지 않은 경우 FatFs 기본값
    switch (command)
    {
        case CTRL_SYNC:
            if (!KSd_WaitReady(xTaskGetTickCount()))
            {
                KSd_Fail();
                return RES_ERROR;
            }
            return RES_OK;
        case GET_SECTOR_COUNT:
            memcpy(buffer, &sectorCount, sizeof(sectorCount));
            return RES_OK;
        case GET_SECTOR_SIZE:
            memcpy(buffer, &sectorSize, sizeof(sectorSize));
            return RES_OK;
        case GET_BLOCK_SIZE:
            memcpy(buffer, &eraseBlocks, sizeof(eraseBlocks));
            return RES_OK;
        default:
            return RES_PARERR;
    }
}

const Diskio_drvTypeDef SD_Driver = {
    .disk_initialize = KSd_Initialize,
    .disk_status = KSd_Status,
    .disk_read = KSd_Read,
    .disk_write = KSd_Write,
    .disk_ioctl = KSd_Ioctl,
};

void BSP_SD_ReadCpltCallback(void)
{
    KSd_NotifyFromISR(K_SD_READ);
}

void BSP_SD_WriteCpltCallback(void)
{
    KSd_NotifyFromISR(K_SD_WRITE);
}

void BSP_SD_AbortCallback(void)
{
    KSd_NotifyFromISR(K_SD_ERROR);
}

void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd)
{
    if (hsd == &hsd1)
    {
        KSd_NotifyFromISR(K_SD_ERROR);
    }
}
