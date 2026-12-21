#include "KApp.h"
#include "KCmd.h"
#include "KDefine.h"
#include "KLogger.h"
#include "KUsb.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"

// 제어 루프 주기 (1ms = 1 kHz)
#define KAPP_PERIOD_MS 1

// CLI·로그 출력 중에는 이 태스크가 잠시 멈출 수 있다(PC가 읽지 않으면 한 번에 최대 100ms). 비행 제어는 우선순위가 더 높은 별도 태스크에 둔다.
static void KApp_Update(void)
{
#if K_DEBUG
    uint8_t c;
    while (KUsb_Read(&c))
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

#if K_DEBUG
    // CubeMX는 USB 초기화를 weak KApp_Task 안에 생성하므로, 그 태스크를 대체하는 여기서 호출한다.
    KUsb_Init();
#endif

    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
