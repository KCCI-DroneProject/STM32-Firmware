#include "KImuCmd.h"

static bool KImuCmd_Read(const char *args)
{
    (void)args;
    /* shortcut: IMU 드라이버가 없어 출력 형식만 정해둔다, KImu 모듈이 생기면 KImu_GetData() 값으로 교체 */
    KCmd_Printf("IMU,%d,%d,%d,%d,%d,%d\r\n", 0, 0, 0, 0, 0, 0);
    return true;
}

KCmdGroup KImuCmd_Get(void)
{
    static const KCmd commands[] = {
        {"read", "", "print accel and gyro (stub: always 0)", KImuCmd_Read, NULL},
    };
    return (KCmdGroup){
        .name = "imu",
        .desc = "IMU sensor",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
