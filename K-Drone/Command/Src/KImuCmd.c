#include "KCmd.h"

#define K_IMU_STREAM_PERIOD_MS 100

static void KImuCmd_Print(void)
{
    KCmd_Printf("IMU,%d,%d,%d,%d,%d,%d\r\n", 0, 0, 0, 0, 0, 0);
}

K_COMMAND_GROUP(imu, "IMU sensor")

K_RELEASE_COMMAND(imu, read, "", "print accel and gyro (stub: always 0)")
{
    KImuCmd_Print();
    return true;
}

K_RELEASE_COMMAND(imu, stream, "", "start or stop continuous print (stub: always 0)")
{
    KCmd_ToggleRepeat(KImuCmd_Print, K_IMU_STREAM_PERIOD_MS);
    return true;
}
