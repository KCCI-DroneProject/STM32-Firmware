#include "KApp.h"
#include "KCmd.h"
#include "KDefine.h"
#include "KImu.h"
#include "KLogger.h"
#include "KMotor.h"
#include "KUsb.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"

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
    if (!KUsb_IsOpen())
    {
        (void)KMotor_Stop();
    }
#endif
    KMotor_Update();
#if K_DEBUG
    KLogger_Update();
#endif
}

bool KApp_Init(void)
{
    KLOG_INFO("KCCI-Drone %s start", K_STM_VERSION);
    // shortcut: IMU가 없어도 CLI로 원인을 보도록 계속 실행한다, 비행 제어를 붙이면 IMU 실패 시 시동을 막는다
    if (!KImu_Init())
    {
        KLOG_ERROR("IMU init fail");
    }
    return true;
}

void KApp_DeInit(void)
{
    (void)KMotor_Stop();
    KLOG_INFO("KCCI-Drone stop");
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
