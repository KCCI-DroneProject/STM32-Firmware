#include "KApp.h"
#include "KBattery.h"
#include "KCmd.h"
#include "KDShot.h"
#include "KDefine.h"
#include "KFlight.h"
#include "KImu.h"
#include "KLogger.h"
#include "KMotor.h"
#include "KUsb.h"
#include "usb_device.h"

void KApp_Update(void)
{
    /* TODO: 시험을 위해 Release에서도 터미널 입력을 처리한다, 배포 전에 다시 제한한다. */
    uint8_t c;
    while (KUsb_Read(&c))
    {
        KCmd_ProcessChar((char)c);
    }
    KCmd_Update();
    KBattery_Update(KFlight_IsArmed());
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

    // IMU가 없어도 CLI로 원인을 보도록 계속 실행한다. 시동은 KArming이 막는다. (정지 보정 전, IMU 읽기 실패)
    if (!KImu_Init())
    {
        KLOG_ERROR("IMU init fail");
    }
    // 보정하지 못해도 전압은 읽을 수 있다. (오차만 커진다)
    if (!KBattery_Init())
    {
        KLOG_ERROR("battery ADC calibration fail");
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
