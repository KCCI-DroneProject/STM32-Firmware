#include "KApp.h"
#include "KCmd.h"
#include "KDefine.h"
#include "KLogger.h"
#include "KUart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"

// 제어 루프 주기 (1ms = 1 kHz)
#define KAPP_PERIOD_MS 1

// CLI·로그 출력이 끝날 때까지 이 태스크가 멈춘다(한 줄 최대 약 11ms). 비행 제어는 우선순위가 더 높은 별도 태스크에 둔다.
static void KApp_Update(void)
{
#if K_DEBUG
    uint8_t c;
    while (KUart_Read(&c))
    {
        KCmd_ProcessChar((char)c);
    }
    KLogger_Update();
#endif
}

bool KApp_Init(void)
{

#if K_DEBUG
    // 항상 마지막에 둔다. FreeRTOS 객체를 만들면 스케줄러 시작까지 인터럽트가 막혀 HAL_Delay가 끝나지 않는다.
    KUart_Init(&K_CLI_UART);
    KLogger_Init();
    KLOG_INFO("KCCI-Drone %s start", K_STM_VERSION);
#endif
    return true;
}

void KApp_DeInit(void)
{
    // 모듈 정리는 모터 정지(출력 0)부터 추가한다.
}

void KApp_Task(void *argument)
{
    (void)argument;

    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
