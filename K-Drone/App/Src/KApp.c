#include "KApp.h"
#include "KCmd.h"
#include "KDShot.h"
#include "KDefine.h"
#include "KImu.h"
#include "KLogger.h"
#include "KMotor.h"
#include "KUsb.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"

// CLI·로그 출력은 USB 전송 타임아웃까지 지연될 수 있어 비행 제어는 별도 태스크에 둔다.
static void KApp_Update(void)
{
#if K_DEBUG
    uint8_t c;
    while (KUsb_Read(&c))
    {
        KCmd_ProcessChar((char)c);
    }
    KCmd_Update();
    KLogger_Update();
#endif
}

bool KApp_Init(void)
{
    if (!KDShot_Init())
    {
        return false;
    }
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
    (void)KMotor_StopAll();
    (void)KDShot_DeInit();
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
