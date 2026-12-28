#include "KCmd.h"

#include <math.h>
#include "KFlight.h"

#define K_ATT_CMD_PRINT_MS    100
/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) 쿼터니언 성분 × 10000 */
#define K_ATT_CMD_QUAT_SCALE  10000.0f

/* 비행 태스크가 계산한 자세 쿼터니언(w, x, y, z)을 출력한다. 오일러 각 변환은 대시보드가 한다.
   정지 보정이 끝나기 전에는 기다리라고 알린다. */
static void KAttitudeCmd_Print(void)
{
    KFlightState state;
    KFlight_GetState(&state);
    if (!state.calibrated)
    {
        KCmd_Printf("att: calibrating, keep still\r\n");
        return;
    }
    KCmd_Printf("ATT,%ld,%ld,%ld,%ld,fail=%lu,late=%lu\r\n", lroundf(state.attitude.w * K_ATT_CMD_QUAT_SCALE),
                lroundf(state.attitude.x * K_ATT_CMD_QUAT_SCALE), lroundf(state.attitude.y * K_ATT_CMD_QUAT_SCALE),
                lroundf(state.attitude.z * K_ATT_CMD_QUAT_SCALE), (unsigned long)state.failCount,
                (unsigned long)state.lateCount);
}

K_COMMAND_GROUP(att, "attitude from flight task (BMI270, 20Hz low-pass, Mahony)")

K_RELEASE_COMMAND(att, stream, "", "start or stop attitude quaternion w,x,y,z (x10000) every 100ms")
{
    KCmd_ToggleRepeat(KAttitudeCmd_Print, K_ATT_CMD_PRINT_MS);
    return true;
}
