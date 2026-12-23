#include "KMotorCmd.h"

#include <string.h>
#include <strings.h>

#include "KDefine.h"
#include "KMotor.h"

static bool KMotorCmd_Test(const char *args)
{
    int32_t motorNumber;
    const bool singleMotor = KCmd_NextInt(&args, 1, K_MOTOR_COUNT, &motorNumber);
    if (!singleMotor)
    {
        char selection[sizeof("all")];
        if (!KCmd_NextWord(&args, selection, sizeof(selection)) || strcasecmp(selection, "all") != 0)
        {
            return false;
        }
    }

    if (args[strspn(args, " ")] != '\0')
    {
        return false;
    }

    bool completed;
    if (singleMotor)
    {
        KCmd_Printf("M%ld DShot300 test starting\r\n", (long)motorNumber);
        completed = KMotor_Test((uint8_t)motorNumber);
    }
    else
    {
        KCmd_Printf("All motors DShot300 test starting\r\n");
        completed = KMotor_TestAll();
    }
    KCmd_Printf(completed ? "DShot300 transmission complete\r\n" : "DShot300 transmission failed\r\n");
    return true;
}

KCmdGroup KMotorCmd_Get(void)
{
    static const KCmd commands[] = {
        {"test", "<1-4|all>", "test selected motors with propellers removed", KMotorCmd_Test, NULL},
    };
    return (KCmdGroup){
        .name = "motor",
        .desc = "bench motor test",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
