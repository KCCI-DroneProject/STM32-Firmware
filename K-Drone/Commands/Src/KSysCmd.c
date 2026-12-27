#include "KCmd.h"

#include "KApp.h"
#include "KDefine.h"
#include "KDfu.h"
#include "KLogger.h"
#include "KMotor.h"
#include "cmsis_os2.h"
#include "main.h"

K_COMMAND_GROUP(sys, "version, tick, log level and DFU")

K_RELEASE_COMMAND(sys, version, "", "print firmware version")
{
    static const char *const lines[] = {K_BANNER};
    for (uint8_t i = 0; i < sizeof(lines) / sizeof(lines[0]); ++i)
    {
        KCmd_Printf("%s\r\n", lines[i]);
    }
    KCmd_Printf("  STM32 Firmware v%s\r\n", K_STM_VERSION);
    return true;
}

K_RELEASE_COMMAND(sys, tick, "", "print uptime in ms")
{
    KCmd_Printf("tick=%lu ms\r\n", (unsigned long)HAL_GetTick());
    return true;
}

K_RELEASE_COMMAND(sys, log, "[0:none 1:error 2:warn 3:info 4:debug]", "get or set log level")
{
    /* 인자가 없으면 현재 레벨만 보여준다. */
    if (args[0] != '\0')
    {
        int32_t level;
        if (!KCmd_NextInt(&args, K_LOG_LEVEL_NONE, K_LOG_LEVEL_DEBUG, &level))
        {
            return false;
        }
        KLogger_SetLevel((KLogLevel)level);
    }

    KCmd_Printf("log level=%u\r\n", KLogger_GetLevel());
    return true;
}

K_COMMAND(sys, dfu, "", "reboot to USB firmware update mode")
{
    if (!KMotor_PrepareDfu())
    {
        KCmd_Printf("stop motors before DFU\r\n");
        return true;
    }
    KCmd_Printf("rebooting to DFU...\r\n");
    KApp_DeInit();
    KLogger_Update();
    osDelay(K_SYS_DFU_DELAY_MS);
    KDfu_Reboot();
    return true;
}
