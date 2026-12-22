#include "KMotorCmd.h"

#include <string.h>

#include "KDefine.h"
#include "KMotor.h"

static bool KMotorCmd_Test(const char *args)
{
    int32_t motorNumber;
    if (!KCmd_NextInt(&args, 1, K_MOTOR_COUNT, &motorNumber) || args[strspn(args, " ")] != '\0')
    {
        return false;
    }

    KCmd_Printf("M%ld PWM test starting\r\n", (long)motorNumber);
    const bool completed = KMotor_Test((uint8_t)motorNumber);
    KCmd_Printf(completed ? "PWM test complete\r\n" : "PWM test failed\r\n");
    return true;
}

KCmdGroup KMotorCmd_Get(void)
{
    static const KCmd commands[] = {
        {"test", "<1-4>", "pulse one motor with propellers removed", KMotorCmd_Test, NULL},
    };
    return (KCmdGroup){
        .name = "motor",
        .desc = "bench motor test",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
