#include "KSdcard.h"

#include "FreeRTOS.h"
#include "KDefine.h"
#include "cmsis_os2.h"
#include "fatfs.h"
#include "queue.h"
#include "sdmmc.h"
#include "task.h"

static const TickType_t timeoutTicks = pdMS_TO_TICKS(K_SD_TIMEOUT_MS);
static uint8_t sdBuffer[K_SD_BLOCK_SIZE * K_SD_BUFFER_BLOCKS] __attribute__((section(".sd_dma"), aligned(32)));
static TaskHandle_t owner;
static QueueHandle_t completionQueue;
static osSemaphoreId_t volumeLock;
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
    if (lun != 0U || !KSd_InTask() || owner != xTaskGetCurrentTaskHandle() || faulted ||
        HAL_SD_GetState(&hsd1) != HAL_SD_STATE_READY)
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

    if (lun != 0U || !KSd_InTask() || faulted)
    {
        return STA_NOINIT;
    }

    // 최초 초기화 요청을 보낸 태스크만 버퍼와 SDMMC1을 사용한다.
    taskENTER_CRITICAL();
    if (owner != NULL && owner != xTaskGetCurrentTaskHandle())
    {
        taskEXIT_CRITICAL();
        return STA_NOINIT;
    }
    owner = xTaskGetCurrentTaskHandle();
    taskEXIT_CRITICAL();

    if (completionQueue == NULL)
    {
        completionQueue = xQueueCreateStatic(1, sizeof(KSdEvent), queueStorage, &queueControl);
        if (completionQueue == NULL)
        {
            return STA_NOINIT;
        }
    }

    // 핀과 클럭 소스는 CubeMX의 HAL_SD_MspInit에서 설정한다.
    hsd1.Instance = SDMMC1;
    hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
    hsd1.Init.ClockDiv = K_SD_CLOCK_DIV;
    if (HAL_SD_Init(&hsd1) != HAL_OK || hsd1.SdCard.LogBlockSize != K_SD_BLOCK_SIZE ||
        hsd1.SdCard.LogBlockNbr == 0U || !KSd_WaitReady(xTaskGetTickCount()))
    {
        (void)HAL_SD_DeInit(&hsd1);
        return STA_NOINIT;
    }
    return 0;
}

static void KSd_Fail(void)
{
    // 진행 중인 DMA가 버퍼를 다시 건드리지 않도록 재부팅까지 SDMMC1만 정지한다.
    HAL_NVIC_DisableIRQ(SDMMC1_IRQn);
    active = false;
    faulted = true;
    __HAL_RCC_SDMMC1_FORCE_RESET();
    // NVIC의 대기 중인 인터럽트를 지우기 전에 RCC의 SDMMC1 리셋 비트 쓰기를 완료한다.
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
    // DMA가 sdBuffer에 접근하거나 완료 인터럽트가 발생하기 전에 버퍼 준비와 상태 플래그 기록을 마친다.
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
            // CPU가 캐시를 무효화하거나 sdBuffer를 읽기 전에 DMA 완료 확인을 위한 레지스터 읽기를 마친다.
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

bool KSd_HasFault(void)
{
    return faulted;
}

FRESULT KSd_Mount(void)
{
    if (!KSd_InTask() || retSD != 0U || faulted || (owner != NULL && owner != xTaskGetCurrentTaskHandle()))
    {
        return FR_NOT_READY;
    }
    if (SDFatFS.fs_type != 0U) // fat12, 16, 32 중 자동인식해서 연결
    {
        return FR_OK;
    }

    const FRESULT result = f_mount(&SDFatFS, SDPath, 1);
    return result;
}

bool KSd_Unmount(void)
{
    if (!KSd_InTask() || retSD != 0U || (owner != NULL && owner != xTaskGetCurrentTaskHandle()))
    {
        return false;
    }
    if (f_mount(NULL, SDPath, 0) != FR_OK)
    {
        return false;
    }
    if (!faulted && HAL_SD_GetState(&hsd1) != HAL_SD_STATE_RESET && HAL_SD_DeInit(&hsd1) != HAL_OK)
    {
        return false;
    }
    // diskio.c가 기억한 초기화 상태도 지워야 카드 교체 후 다시 초기화한다.
    if (FATFS_UnLinkDriver(SDPath) != 0U)
    {
        return false;
    }
    MX_FATFS_Init();
    owner = NULL;
    return retSD == 0U;
}

/* 단일 볼륨의 정적 세마포어를 마운트 해제 후에도 유지한다. */
int ff_cre_syncobj(BYTE vol, _SYNC_t *sobj)
{
    static StaticSemaphore_t control;
    if (vol != 0U)
    {
        return 0;
    }
    if (volumeLock == NULL)
    {
        const osSemaphoreAttr_t attr = {.cb_mem = &control, .cb_size = sizeof(control)};
        volumeLock = osSemaphoreNew(1, 1, &attr);
    }
    *sobj = volumeLock;
    return volumeLock != NULL;
}

int ff_del_syncobj(_SYNC_t sobj)
{
    return sobj == volumeLock;
}

int ff_req_grant(_SYNC_t sobj)
{
    const osStatus_t status = osSemaphoreAcquire(sobj, _FS_TIMEOUT);
    return status == osOK;
}

void ff_rel_grant(_SYNC_t sobj)
{
    (void)osSemaphoreRelease(sobj);
}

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
