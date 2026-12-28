#include "KCmd.h"

#include <math.h>
#include "KFlight.h"

#define K_CONTROL_CMD_PRINT_MS    100
#define K_CONTROL_CMD_PERCENT     100.0f
/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) 쿼터니언 성분 × 10000 */
#define K_CONTROL_CMD_QUAT_SCALE  10000.0f

/* 제어기가 계산한 M1~M4 값을 출력한다. 모터로는 보내지 않는다. */
static void KControlCmd_Print(void)
{
    KFlightState state;
    KFlight_GetState(&state);
    if (!state.calibrated)
    {
        KCmd_Printf("ctrl: calibrating, keep still\r\n");
        return;
    }
    // R, P, Y: 축별로 모터에 더한 값(DShot). R은 왼쪽(M1, M2), P는 앞(M2, M4), Y는 반시계 모터(M1, M4)에 더하고 반대쪽에서 뺀다.
    KCmd_Printf("CTRL,thr=%d,M1=%u,M2=%u,M3=%u,M4=%u,R=%d,P=%d,Y=%d,qw=%ld,qx=%ld,qy=%ld,qz=%ld\r\n",
                (int)lroundf(state.throttle * K_CONTROL_CMD_PERCENT), state.motorOutputs[K_MOTOR_1],
                state.motorOutputs[K_MOTOR_2], state.motorOutputs[K_MOTOR_3], state.motorOutputs[K_MOTOR_4],
                state.axisOutputs[0], state.axisOutputs[1], state.axisOutputs[2],
                lroundf(state.attitude.w * K_CONTROL_CMD_QUAT_SCALE), lroundf(state.attitude.x * K_CONTROL_CMD_QUAT_SCALE),
                lroundf(state.attitude.y * K_CONTROL_CMD_QUAT_SCALE), lroundf(state.attitude.z * K_CONTROL_CMD_QUAT_SCALE));
}

K_COMMAND_GROUP(ctrl, "attitude controller, computed only (motors are not driven)")

K_RELEASE_COMMAND(ctrl, throttle, "<0-100>", "set throttle % for computing, 0 clears integrators")
{
    int32_t percent;
    if (!KCmd_NextInt(&args, 0, (int32_t)K_CONTROL_CMD_PERCENT, &percent) || args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    KFlight_SetThrottle((float)percent / K_CONTROL_CMD_PERCENT);
    KCmd_Printf("ctrl throttle %ld%%\r\n", (long)percent);
    return true;
}

K_RELEASE_COMMAND(ctrl, stream, "", "start or stop M1-M4, axis outputs R/P/Y (DShot value), attitude quaternion (x10000) every 100ms")
{
    KCmd_ToggleRepeat(KControlCmd_Print, K_CONTROL_CMD_PRINT_MS);
    return true;
}
