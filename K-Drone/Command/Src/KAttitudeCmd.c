#include "KCmd.h"

#include <math.h>
#include "KAttitude.h"
#include "KImu.h"
#include "KImuFilter.h"
#include "main.h"

/* 자세 추정에는 정지 노이즈가 가장 낮은 BMI270을 쓴다. (BMI088 자이로 std 8~11, BMI270 4 mrad/s) */
#define K_ATT_CMD_IMU         K_IMU_BMI270
#define K_ATT_CMD_PERIOD_MS   1
#define K_ATT_CMD_CALIB_COUNT 1000U
#define K_ATT_CMD_AXIS_COUNT  3
/* 보정 중 자이로 표준편차가 이보다 크면 움직인 것으로 보고 다시 모은다. (정지 때 BMI270은 4~5 mrad/s) */
#define K_ATT_CMD_STILL_GYRO_STD 0.010f
#define K_ATT_CMD_MILLI       1000.0f
#define K_ATT_CMD_PRINT_MS    100U
#define K_ATT_CMD_MS_PER_SEC  1000.0f
#define K_ATT_CMD_SAMPLE_HZ   (K_ATT_CMD_MS_PER_SEC / K_ATT_CMD_PERIOD_MS)
/* ArduPilot 기본값(INS_GYRO_FILTER, INS_ACCEL_FILTER). 모터 진동(100Hz 이상)을 1/25 이하로 줄이고 약 10ms 늦어진다. */
#define K_ATT_CMD_FILTER_HZ   20.0f
/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) 0.01도 단위 */
#define K_ATT_CMD_RAD_TO_CDEG 5729.578f

/* att stream 반복 상태. KCmd 반복 함수(KApp 태스크)에서만 쓴다. */
static KImuData calibSum;
static float gyroSquareSum[K_ATT_CMD_AXIS_COUNT];
static uint16_t calibCount;
static uint32_t lastUpdateTick;
static uint32_t lastPrintTick;
static uint32_t failCount;

static void KAttitudeCmd_Accumulate(KImuData *sum, const KImuData *data)
{
    sum->accX += data->accX;
    sum->accY += data->accY;
    sum->accZ += data->accZ;
    sum->gyroX += data->gyroX;
    sum->gyroY += data->gyroY;
    sum->gyroZ += data->gyroZ;
}

static void KAttitudeCmd_ResetCalibration(void)
{
    memset(&calibSum, 0, sizeof(calibSum));
    memset(gyroSquareSum, 0, sizeof(gyroSquareSum));
    calibCount = 0;
}

/* 정지 상태 평균으로 자이로 오프셋과 처음 기울기를 잡는다.
   보정 중에 기체를 만지면 오프셋이 틀어져 roll/pitch가 어긋나고 yaw가 계속 흐르므로, 자이로가 흔들렸으면 처음부터 다시 모은다. */
static void KAttitudeCmd_Calibrate(const KImuData *data, const uint32_t now)
{
    KAttitudeCmd_Accumulate(&calibSum, data);
    gyroSquareSum[0] += data->gyroX * data->gyroX;
    gyroSquareSum[1] += data->gyroY * data->gyroY;
    gyroSquareSum[2] += data->gyroZ * data->gyroZ;
    calibCount++;
    if (calibCount < K_ATT_CMD_CALIB_COUNT)
    {
        return;
    }

    const float count = (float)K_ATT_CMD_CALIB_COUNT;
    const KImuData average = {
        .accX = calibSum.accX / count,
        .accY = calibSum.accY / count,
        .accZ = calibSum.accZ / count,
        .gyroX = calibSum.gyroX / count,
        .gyroY = calibSum.gyroY / count,
        .gyroZ = calibSum.gyroZ / count,
    };

    // 분산 = 제곱 평균 - 평균 제곱. 자이로는 0 근처라 float에서도 작은 분산이 남는다.
    const float averageGyro[K_ATT_CMD_AXIS_COUNT] = {average.gyroX, average.gyroY, average.gyroZ};
    float maxGyroStd = 0.0f;
    for (uint8_t axis = 0; axis < K_ATT_CMD_AXIS_COUNT; axis++)
    {
        const float variance = gyroSquareSum[axis] / count - averageGyro[axis] * averageGyro[axis];
        maxGyroStd = fmaxf(maxGyroStd, sqrtf(fmaxf(variance, 0.0f)));
    }
    if (maxGyroStd > K_ATT_CMD_STILL_GYRO_STD)
    {
        KCmd_Printf("att: moving (gyro std %d mrad/s), keep still\r\n", (int)(maxGyroStd * K_ATT_CMD_MILLI));
        KAttitudeCmd_ResetCalibration();
        return;
    }

    KAttitude_Reset(&average);
    KImuFilter_Reset(K_ATT_CMD_SAMPLE_HZ, K_ATT_CMD_FILTER_HZ, &average);
    lastUpdateTick = now;
    lastPrintTick = now;
    KCmd_Printf("att: calibrated, roll,pitch,yaw (0.01 deg)\r\n");
}

/* 1ms마다 IMU를 20Hz 필터로 거른 뒤 자세를 갱신하고 100ms마다 출력한다. 처음 1초는 정지 보정에 쓴다.
   TODO: KApp 루프가 밀리면(모터 구동 중 약 15%, 출력 때 최대 100ms) 필터는 1ms 간격으로 여기고 자이로는 한 샘플로 적분한다,
   비행 태스크에서 일정한 주기로 읽으면 해결된다 */
static void KAttitudeCmd_Update(void)
{
    const uint32_t now = HAL_GetTick();
    KImuData data;
    if (!KImu_Read(K_ATT_CMD_IMU, &data))
    {
        failCount++;
        return;
    }
    if (calibCount < K_ATT_CMD_CALIB_COUNT)
    {
        KAttitudeCmd_Calibrate(&data, now);
        return;
    }

    const float dt = (float)(now - lastUpdateTick) / K_ATT_CMD_MS_PER_SEC;
    lastUpdateTick = now;
    KImuFilter_Apply(&data);
    KAttitude_Update(&data, dt);

    if (now - lastPrintTick >= K_ATT_CMD_PRINT_MS)
    {
        lastPrintTick = now;
        KAttitudeEuler euler;
        KAttitude_GetEuler(&euler);
        KCmd_Printf("ATT,%d,%d,%d,fail=%lu\r\n", (int)(euler.roll * K_ATT_CMD_RAD_TO_CDEG),
                    (int)(euler.pitch * K_ATT_CMD_RAD_TO_CDEG), (int)(euler.yaw * K_ATT_CMD_RAD_TO_CDEG),
                    (unsigned long)failCount);
    }
}

K_COMMAND_GROUP(att, "attitude estimate (BMI270, 20Hz low-pass, Mahony)")

K_RELEASE_COMMAND(att, stream, "", "start or stop: keep still 1s (retry if moved), then roll/pitch/yaw every 100ms")
{
    // 켜든 끄든 처음부터 다시 보정하도록 비운다.
    KAttitudeCmd_ResetCalibration();
    failCount = 0;
    KCmd_ToggleRepeat(KAttitudeCmd_Update, K_ATT_CMD_PERIOD_MS);
    return true;
}
