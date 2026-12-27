#include "KMotorCmd.h"

#include "KDefine.h"
#include "KMotor.h"

#define K_MOTOR_CMD_STRINGIFY(value) #value
#define K_MOTOR_CMD_TEXT(value) K_MOTOR_CMD_STRINGIFY(value)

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

    int32_t throttle = K_MOTOR_IDLE_THROTTLE;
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

    bool success;
    if (motorNumber == 0)
    {
        uint16_t outputs[K_MOTOR_COUNT];
        for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
        {
            outputs[i] = (uint16_t)throttle;
        }
        success = KMotor_SetOutputs(outputs, (uint32_t)durationMs);
    }
    else
    {
        const KMotorId motor = (KMotorId)(motorNumber - 1);
        success = KMotor_Run(motor, (uint16_t)throttle, (uint32_t)durationMs);
    }
    if (!success)
    {
        KCmd_Printf("DShot300 command failed\r\n");
        return true;
    }
    uint16_t speeds[K_MOTOR_COUNT];
    for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
    {
        (void)KMotor_GetSpeed((KMotorId)i, &speeds[i]);
    }
    KCmd_Printf("DShot300 M1=%u M2=%u M3=%u M4=%u\r\n",
                speeds[K_MOTOR_1], speeds[K_MOTOR_2], speeds[K_MOTOR_3], speeds[K_MOTOR_4]);
    return true;
}

static bool KMotorCmd_Test(const char *args)
{
    const bool valid = KMotorCmd_Run(args, true);
    return valid;
}

static bool KMotorCmd_Set(const char *args)
{
    if (!KMotorCmd_Run(args, false))
    {
        (void)KMotor_StopAll();
        return false;
    }
    return true;
}

static bool KMotorCmd_Arm(const char *args)
{
    if (*args != '\0' || !KMotor_Arm())
    {
        (void)KMotor_StopAll();
        KCmd_Printf("DShot300 rejected\r\n");
        return true;
    }
    KCmd_Printf("DShot300 preparing\r\n");
    return true;
}

static bool KMotorCmd_Drive(const char *args)
{
    int32_t throttle;
    bool running;
    if (!KCmd_NextInt(&args, K_MOTOR_IDLE_THROTTLE, K_MOTOR_MAX_THROTTLE, &throttle) ||
        args[strspn(args, " ")] != '\0' || !KMotor_Drive((uint16_t)throttle, &running))
    {
        (void)KMotor_StopAll();
        KCmd_Printf("DShot300 rejected\r\n");
        return true;
    }
    KCmd_Printf("DShot300 %s\r\n", running ? "running" : "preparing");
    return true;
}

static bool KMotorCmd_Stop(const char *args)
{
    if (*args != '\0' && strcasecmp(args, "all") != 0)
    {
        int32_t number;
        if (!KCmd_NextInt(&args, 1, K_MOTOR_COUNT, &number) || args[strspn(args, " ")] != '\0')
        {
            (void)KMotor_StopAll();
            return false;
        }
        if (KMotor_Stop((KMotorId)(number - 1)))
        {
            KCmd_Printf("DShot300 M%ld stopped\r\n", (long)number);
        }
        else
        {
            KCmd_Printf("DShot300 stop failed\r\n");
        }
        return true;
    }
    const bool stopped = KMotor_StopAll();
    KCmd_Printf(stopped ? "DShot300 output off\r\n" : "DShot300 stop failed\r\n");
    return true;
}

KCmdGroup KMotorCmd_Get(void)
{
    static const KCmd commands[] = {
        {"test", "<1-4|all>", "test selected motors with propellers removed", KMotorCmd_Test, NULL},
        {"set", "<1-4|all> <0|48-2047> [ms]",
         "1-" K_MOTOR_CMD_TEXT(K_MOTOR_MAX_MS) " ms, default " K_MOTOR_CMD_TEXT(K_MOTOR_DEFAULT_MS) ". Other motors unchanged",
         KMotorCmd_Set, NULL},
        {"arm", "", "continuous bench test, remove propellers", KMotorCmd_Arm, NULL},
        {"drive", "<" K_MOTOR_CMD_TEXT(K_MOTOR_IDLE_THROTTLE) "-2047>",
         "refresh all every 100 ms, use " K_MOTOR_CMD_TEXT(K_MOTOR_IDLE_THROTTLE) " while preparing",
         KMotorCmd_Drive, NULL},
        {"stop", "[1-4|all]", "stop selected motor or all by default", KMotorCmd_Stop, NULL},
    };
    return (KCmdGroup){
        .name = "motor",
        .desc = "bench motor control (remove propellers)",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
