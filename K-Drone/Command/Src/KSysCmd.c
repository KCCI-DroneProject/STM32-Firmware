#include "KSysCmd.h"

#include "KLogger.h"
#include "main.h"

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

KCmdGroup KSysCmd_Get(void)
{
    static const KCmd commands[] = {
        {"tick", "", "print uptime in ms", KSysCmd_Tick, NULL},
        {"log", "[0:none 1:error 2:warn 3:info 4:debug]", "get or set log level", KSysCmd_Log, NULL},
    };
    return (KCmdGroup){
        .name = "sys",
        .desc = "system tick and log level",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
