#include "KCmd.h"

#include <math.h>
#include "KFlight.h"

#define K_CONTROL_CMD_PRINT_MS    100
#define K_CONTROL_CMD_PERCENT     100.0f
#define K_CONTROL_CMD_STRINGIFY(value) #value
#define K_CONTROL_CMD_TEXT(value)      K_CONTROL_CMD_STRINGIFY(value)
/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) 쿼터니언 성분 × 10000 */
#define K_CONTROL_CMD_QUAT_SCALE  10000.0f

/* 제어기가 계산한 M1~M4 값을 출력한다. 시동 중(arm=1, 2)일 때만 모터로 보낸다. */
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
    // arm: 0 해제, 1 ESC 준비(아이들), 2 시동 (모터로 출력 중). fly: 1이면 이륙했다고 보고 적분한다
    // lim: 출력 한계에 걸린 축 (roll 1, pitch 2, yaw 4를 더한 값). 이 축은 적분이 커지지 않는다
    KCmd_Printf("CTRL,arm=%u,fly=%u,lim=%u,thr=%d,M1=%u,M2=%u,M3=%u,M4=%u,R=%d,P=%d,Y=%d,qw=%ld,qx=%ld,qy=%ld,"
                "qz=%ld\r\n",
                (unsigned)state.armState, (unsigned)state.flying, (unsigned)state.limits,
                (int)lroundf(state.throttle * K_CONTROL_CMD_PERCENT),
                state.motorOutputs[K_MOTOR_1], state.motorOutputs[K_MOTOR_2], state.motorOutputs[K_MOTOR_3],
                state.motorOutputs[K_MOTOR_4], state.axisOutputs[0], state.axisOutputs[1], state.axisOutputs[2],
                lroundf(state.attitude.w * K_CONTROL_CMD_QUAT_SCALE), lroundf(state.attitude.x * K_CONTROL_CMD_QUAT_SCALE),
                lroundf(state.attitude.y * K_CONTROL_CMD_QUAT_SCALE), lroundf(state.attitude.z * K_CONTROL_CMD_QUAT_SCALE));
}

K_COMMAND_GROUP(ctrl, "attitude controller, drives motors only while armed")

K_RELEASE_COMMAND(ctrl, throttle, "<0-" K_CONTROL_CMD_TEXT(K_FLIGHT_MAX_THROTTLE_PERCENT) ">",
                  "set throttle %, 0 clears integrators. While armed, resend within 500 ms")
{
    int32_t percent;
    if (!KCmd_NextInt(&args, 0, K_FLIGHT_MAX_THROTTLE_PERCENT, &percent) || args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    KFlight_SetThrottle((float)percent / K_CONTROL_CMD_PERCENT);
    KCmd_Printf("ctrl throttle %ld%%\r\n", (long)percent);
    return true;
}

// 모터를 돌리므로 motor 그룹처럼 Debug 빌드에만 둔다.
K_COMMAND(ctrl, arm, "", "arm after checks (calibrated, IMU, tilt, throttle 0), remove propellers")
{
    if (args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    KFlight_RequestArm();
    KCmd_Printf("ctrl: arm requested\r\n");
    return true;
}

K_RELEASE_COMMAND(ctrl, disarm, "", "stop motors and disarm")
{
    if (args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    KFlight_RequestDisarm();
    KCmd_Printf("ctrl: disarm requested\r\n");
    return true;
}

// 모터를 돌리지 않으므로 Release에도 둔다.
K_RELEASE_COMMAND(ctrl, level, "", "measure level trim for 1 s, disarmed and still on a level surface")
{
    if (args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    KFlight_RequestLevel();
    KCmd_Printf("ctrl: level requested\r\n");
    return true;
}

K_RELEASE_COMMAND(ctrl, stream, "",
                  "start or stop arm state, M1-M4, axis outputs R/P/Y (DShot), quaternion (x10000) every 100ms")
{
    KCmd_ToggleRepeat(KControlCmd_Print, K_CONTROL_CMD_PRINT_MS);
    return true;
}
