#include "KCmd.h"

#include "KFlight.h"

#define K_ATT_CMD_PRINT_MS    100
/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) 0.01도 단위 */
#define K_ATT_CMD_RAD_TO_CDEG 5729.578f

/* 비행 태스크가 계산한 자세를 출력한다. 정지 보정이 끝나기 전에는 기다리라고 알린다. */
static void KAttitudeCmd_Print(void)
{
    KFlightState state;
    KFlight_GetState(&state);
    if (!state.calibrated)
    {
        KCmd_Printf("att: calibrating, keep still\r\n");
        return;
    }
    KCmd_Printf("ATT,%d,%d,%d,fail=%lu,late=%lu\r\n", (int)(state.euler.roll * K_ATT_CMD_RAD_TO_CDEG),
                (int)(state.euler.pitch * K_ATT_CMD_RAD_TO_CDEG), (int)(state.euler.yaw * K_ATT_CMD_RAD_TO_CDEG),
                (unsigned long)state.failCount, (unsigned long)state.lateCount);
}

K_COMMAND_GROUP(att, "attitude from flight task (BMI270, 20Hz low-pass, Mahony)")

K_RELEASE_COMMAND(att, stream, "", "start or stop roll/pitch/yaw (0.01 deg) every 100ms")
{
    KCmd_ToggleRepeat(KAttitudeCmd_Print, K_ATT_CMD_PRINT_MS);
    return true;
}
