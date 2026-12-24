#include "KDShot.h"

#include "KDefine.h"
#include "KLogger.h"
#include "tim.h"

#define DSHOT_CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E)

#define DSHOT_BITS 16U
#define DSHOT_IDLE_BITS 2U
#define DSHOT_TIMER_HZ 200000000U
#define DSHOT_BIT_TICKS 667U  /* TIM1 200 MHz / 300 kbit/s 반올림 */
#define DSHOT_ZERO_TICKS 250U /* 비트 주기의 3/8 */
#define DSHOT_ONE_TICKS 500U  /* 비트 주기의 6/8 */

_Static_assert(K_MOTOR_COUNT == 4, "TIM1 DMA burst requires four channels");

/* DMA1은 기본 .bss가 있는 DTCM에 접근할 수 없다. */
static uint32_t frame[DSHOT_BITS + DSHOT_IDLE_BITS][K_MOTOR_COUNT] __attribute__((section(".motor_dma"), aligned(32)));
static DMA_HandleTypeDef motorDma = {
    .Instance = DMA1_Stream0,
    .Init =
        {
            .Request = DMA_REQUEST_TIM1_UP,
            .Direction = DMA_MEMORY_TO_PERIPH,
            .PeriphInc = DMA_PINC_DISABLE,
            .MemInc = DMA_MINC_ENABLE,
            .PeriphDataAlignment = DMA_PDATAALIGN_WORD,
            .MemDataAlignment = DMA_MDATAALIGN_WORD,
            .Mode = DMA_NORMAL,
            .Priority = DMA_PRIORITY_HIGH,
            /* TIM1 갱신마다 CCR1~4에 쓸 네 워드를 미리 읽는다. */
            .FIFOMode = DMA_FIFOMODE_ENABLE,
            .FIFOThreshold = DMA_FIFO_THRESHOLD_FULL,
        },
};

static void KDShot_SetIdleTimer(const uint32_t prescaler, const uint32_t period)
{
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    TIM1->CCR4 = 0U;
    TIM1->PSC = prescaler;
    TIM1->ARR = period;
    TIM1->EGR = TIM_EGR_UG;
}

bool KDShot_Init(void)
{
    KDShot_Disable();
    /* 현재 APB2 분주비는 2다. */
    const uint32_t timerHz = HAL_RCC_GetPCLK2Freq() * 2U;
    if (timerHz != DSHOT_TIMER_HZ)
    {
        KLOG_ERROR("DShot TIM1 clock=%lu expected=%u", (unsigned long)timerHz, DSHOT_TIMER_HZ);
        return false;
    }

    __HAL_RCC_DMA1_CLK_ENABLE();
    if (HAL_DMA_Init(&motorDma) != HAL_OK)
    {
        KLOG_ERROR("DShot DMA init err=0x%lx", (unsigned long)motorDma.ErrorCode);
        return false;
    }

    return true;
}

bool KDShot_Enable(void)
{
    if (motorDma.State != HAL_DMA_STATE_READY)
    {
        return false;
    }

    /* CubeMX의 PWM 설정은 모터 출력 중에만 바꾼다. */
    KDShot_SetIdleTimer(0U, DSHOT_BIT_TICKS - 1U);
    TIM1->DCR = TIM_DMABASE_CCR1 | TIM_DMABURSTLENGTH_4TRANSFERS;
    SET_BIT(TIM1->CCER, DSHOT_CHANNELS);
    __HAL_TIM_MOE_ENABLE(&htim1);

    return true;
}

void KDShot_BuildFrame(const uint16_t outputs[K_MOTOR_COUNT])
{
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; ++motor)
    {
        /* MicoAir743v2의 M1~M4는 CCR4~CCR1 순서다. 정지 패킷은 0x0000이다. */
        const uint8_t channel = K_MOTOR_COUNT - 1U - motor;
        /* 단방향 DShot은 텔레메트리 요청 비트를 0으로 두고 12비트의 니블을 XOR한다. */
        const uint16_t payload = outputs[motor] << 1;
        const uint16_t checksum = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0FU;
        const uint16_t packet = (payload << 4) | checksum;
        for (uint8_t bit = 0; bit < DSHOT_BITS; ++bit)
        {
            frame[bit][channel] = (packet & (0x8000U >> bit)) != 0U ? DSHOT_ONE_TICKS : DSHOT_ZERO_TICKS;
        }
    }

    /* CCR 프리로드가 한 주기 늦게 반영되므로 DMA 완료 전에 이미 LOW가 되도록 한다. */
    memset(&frame[DSHOT_BITS], 0, DSHOT_IDLE_BITS * sizeof(frame[0]));
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_CleanDCache_by_Addr((uint32_t *)frame, sizeof(frame));
    }
    __DSB();
}

bool KDShot_SendFrame(void)
{
    const uint32_t wordCount = sizeof(frame) / sizeof(uint32_t);
    /* 단발 전송만 사용해 태스크가 중단돼도 마지막 스로틀이 반복되지 않게 한다. */
    /* DMA를 준비한 뒤 카운터를 시작해 첫 갱신까지 한 비트 시간을 확보한다. */
    TIM1->CNT = 0U;
    HAL_StatusTypeDef status = HAL_DMA_Start(&motorDma, (uint32_t)frame, (uint32_t)&TIM1->DMAR, wordCount);
    const bool started = status == HAL_OK;
    if (started)
    {
        __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_UPDATE);
        __HAL_TIM_ENABLE(&htim1);
        status = HAL_DMA_PollForTransfer(&motorDma, HAL_DMA_FULL_TRANSFER, DSHOT_DMA_TIMEOUT_MS);
        __HAL_TIM_DISABLE_DMA(&htim1, TIM_DMA_UPDATE);
        /* HAL의 타이머 정지 매크로는 출력 채널이 켜져 있으면 정지하지 않는다. */
        CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
    }
    if (status != HAL_OK || motorDma.ErrorCode != HAL_DMA_ERROR_NONE)
    {
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        KLOG_ERROR("DShot DMA %s status=%u err=0x%lx left=%lu",
                   started ? "poll" : "start", (unsigned)status, (unsigned long)motorDma.ErrorCode,
                   (unsigned long)__HAL_DMA_GET_COUNTER(&motorDma));
        return false;
    }
    return true;
}

void KDShot_Disable(void)
{
    /* 전송 오류 시에도 출력을 먼저 차단한 뒤 타이머를 정지 상태로 되돌린다. */
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    CLEAR_BIT(TIM1->CCER, DSHOT_CHANNELS);
    __HAL_TIM_DISABLE_DMA(&htim1, TIM_DMA_UPDATE);
    __HAL_TIM_DISABLE(&htim1);
    TIM1->DCR = 0U;
    KDShot_SetIdleTimer(htim1.Init.Prescaler, htim1.Init.Period);
}

bool KDShot_DeInit(void)
{
    KDShot_Disable();
    /* 클럭 검사에서 초기화가 중단돼도 앱 종료 경로로 들어온다. */
    if (motorDma.State == HAL_DMA_STATE_RESET)
    {
        return true;
    }
    const HAL_StatusTypeDef dmaStatus = HAL_DMA_DeInit(&motorDma);
    if (dmaStatus != HAL_OK)
    {
        KLOG_ERROR("DShot DMA deinit status=%u", (unsigned)dmaStatus);
        return false;
    }
    return true;
}
