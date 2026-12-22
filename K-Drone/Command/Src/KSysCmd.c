#include "KSysCmd.h"

#include "KApp.h"
#include "KDfu.h"
#include "KLogger.h"
#include "cmsis_os2.h"
#include "main.h"

/* 재부팅 전에 안내 문구와 종료 로그가 PC로 전송될 시간 */
#define K_SYS_DFU_DELAY_MS 100

static bool KSysCmd_Tick(const char *args)
{
    (void)args;
    KCmd_Printf("tick=%lu ms\r\n", (unsigned long)HAL_GetTick());
    return true;
}

static bool KSysCmd_Log(const char *args)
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

/* shortcut: 비행 중인지 확인하지 않는다, 시동(arm) 상태가 생기면 시동 중에는 거부한다. */
static bool KSysCmd_Dfu(const char *args)
{
    (void)args;
    KCmd_Printf("rebooting to DFU...\r\n");
    KApp_DeInit();
    KLogger_Update();
    osDelay(K_SYS_DFU_DELAY_MS);
    KDfu_Reboot();
    return true;
}

KCmdGroup KSysCmd_Get(void)
{
    static const KCmd commands[] = {
        {"tick", "", "print uptime in ms", KSysCmd_Tick, NULL},
        {"log", "[0:none 1:error 2:warn 3:info 4:debug]", "get or set log level", KSysCmd_Log, NULL},
        {"dfu", "", "reboot to USB firmware update mode", KSysCmd_Dfu, NULL},
    };
    return (KCmdGroup){
        .name = "sys",
        .desc = "system tick, log level and DFU",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
