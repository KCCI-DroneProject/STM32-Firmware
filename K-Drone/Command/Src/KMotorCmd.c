#include "KMotorCmd.h"

#include <string.h>
#include <strings.h>

#include "KDefine.h"
#include "KMotor.h"

#define K_MOTOR_TEST_THROTTLE 148
#define K_MOTOR_DEFAULT_MS 500

static bool KMotorCmd_Run(const char *args, const bool test)
{
    int32_t motorNumber = 0;
    if (!KCmd_NextInt(&args, 1, K_MOTOR_COUNT, &motorNumber))
    {
        char selection[sizeof("all")];
        if (!KCmd_NextWord(&args, selection, sizeof(selection)) || strcasecmp(selection, "all") != 0)
        {
            return false;
        }
    }

    int32_t throttle = K_MOTOR_TEST_THROTTLE;
    int32_t durationMs = K_MOTOR_DEFAULT_MS;
    if (!test)
    {
        if (!KCmd_NextInt(&args, 0, K_MOTOR_MAX_THROTTLE, &throttle) ||
            (throttle != 0 && throttle < (int32_t)K_MOTOR_MIN_THROTTLE))
        {
            return false;
        }
        if (args[strspn(args, " ")] != '\0' && !KCmd_NextInt(&args, 1, K_MOTOR_MAX_MS, &durationMs))
        {
            return false;
        }
    }
    if (args[strspn(args, " ")] != '\0')
    {
        return false;
    }

    uint16_t outputs[K_MOTOR_COUNT] = {0};
    for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
    {
        if (motorNumber == 0 || motorNumber == i + 1)
        {
            outputs[i] = (uint16_t)throttle;
        }
    }
    if (!KMotor_SetOutputs(outputs, (uint32_t)durationMs))
    {
        KCmd_Printf("DShot300 command failed\r\n");
        return true;
    }
    KCmd_Printf("DShot300 M1=%u M2=%u M3=%u M4=%u for %ld ms\r\n",
                outputs[0], outputs[1], outputs[2], outputs[3], (long)durationMs);
    return true;
}

static bool KMotorCmd_Test(const char *args)
{
    return KMotorCmd_Run(args, true);
}

static bool KMotorCmd_Set(const char *args)
{
    if (!KMotorCmd_Run(args, false))
    {
        (void)KMotor_Stop();
        return false;
    }
    return true;
}

static bool KMotorCmd_Stop(const char *args)
{
    (void)args;
    const bool stopped = KMotor_Stop();
    KCmd_Printf(stopped ? "DShot300 output off\r\n" : "DShot300 stop failed\r\n");
    return true;
}

KCmdGroup KMotorCmd_Get(void)
{
    static const KCmd commands[] = {
        {"test", "<1-4|all>", "test selected motors with propellers removed", KMotorCmd_Test, NULL},
        {"set", "<1-4|all> <0|48-2047> [ms]", "1-50000 ms, default 500. Other motors stop", KMotorCmd_Set, NULL},
        {"stop", "", "stop all motors", KMotorCmd_Stop, NULL},
    };
    return (KCmdGroup){
        .name = "motor",
        .desc = "bench motor control (remove propellers)",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
