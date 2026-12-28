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
    /* TODO: 시험을 위해 Release에서도 터미널 입력을 처리한다, 배포 전에 다시 제한한다. */
    uint8_t c;
    while (KUsb_Read(&c))
    {
        KCmd_ProcessChar((char)c);
    }
    KCmd_Update();
#if K_DEBUG
    KLogger_Update();
#endif
}

bool KApp_Init(void)
{
    if (!KDShot_Init())
    {
        return false;
    }

    static const char *const lines[] = {K_BANNER};
    for (uint8_t i = 0; i < sizeof(lines) / sizeof(lines[0]); ++i)
    {
        KLOG_INFO("%s", lines[i]);
    }
    KLOG_INFO("  STM32 Firmware v%s", K_STM_VERSION);

    // TODO: IMU가 없어도 CLI로 원인을 보도록 계속 실행한다, 비행 제어를 붙이면 IMU 실패 시 시동을 막는다
    if (!KImu_Init())
    {
        KLOG_ERROR("IMU init fail");
    }
    // FreeRTOS 객체를 만든 뒤에는 스케줄러 시작까지 HAL_Delay를 쓸 수 없으므로 마지막에 만든다.
    KMotor_Init();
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

    // CubeMX는 USB 초기화를 weak KApp_Task 안에 생성하므로, 그 태스크를 대체하는 여기서 호출한다.
    KUsb_Init();

    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
