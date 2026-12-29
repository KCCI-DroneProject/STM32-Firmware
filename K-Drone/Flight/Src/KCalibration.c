#include "KCalibration.h"

#include <math.h>
#include <string.h>
#include "KLogger.h"

/* 1ms마다 모으므로 1초다. */
#define K_CALIBRATION_SAMPLE_COUNT   1000U
#define K_CALIBRATION_AXIS_COUNT     3
/* 모으는 동안 자이로 표준편차가 이보다 크면 움직인 것으로 보고 다시 모은다. (정지 때 BMI270은 4~5 mrad/s) */
#define K_CALIBRATION_STILL_GYRO_STD 0.010f
#define K_CALIBRATION_MILLI          1000.0f
/* 수평 보정이 이보다 크면 바닥이 기울었거나 보드가 잘못 붙은 것으로 보고 거부한다. (ArduPilot 수평 보정 한계 10도) */
#define K_CALIBRATION_MAX_TRIM_DEG   10.0f
#define K_CALIBRATION_CENTI          100.0f
/* 수평 보정 로그는 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) */
#define K_CALIBRATION_TRIM_SCALE     1000000.0f

/* 정지 보정과 수평 보정이 함께 쓰는 평균 상태. 비행 태스크에서만 쓴다. */
static KImuData calibSum;
static float gyroSquareSum[K_CALIBRATION_AXIS_COUNT];
static uint16_t calibCount;

static void KCalibration_Reset(void)
{
    memset(&calibSum, 0, sizeof(calibSum));
    memset(gyroSquareSum, 0, sizeof(gyroSquareSum));
    calibCount = 0;
}

KCalibrationResult KCalibration_CollectStill(const KImuData *data, KImuData *average)
{
    calibSum.accX += data->accX;
    calibSum.accY += data->accY;
    calibSum.accZ += data->accZ;
    calibSum.gyroX += data->gyroX;
    calibSum.gyroY += data->gyroY;
    calibSum.gyroZ += data->gyroZ;
    gyroSquareSum[0] += data->gyroX * data->gyroX;
    gyroSquareSum[1] += data->gyroY * data->gyroY;
    gyroSquareSum[2] += data->gyroZ * data->gyroZ;
    calibCount++;
    if (calibCount < K_CALIBRATION_SAMPLE_COUNT)
    {
        return K_CALIBRATION_COLLECTING;
    }

    const float count = (float)K_CALIBRATION_SAMPLE_COUNT;
    *average = (KImuData){
        .accX = calibSum.accX / count,
        .accY = calibSum.accY / count,
        .accZ = calibSum.accZ / count,
        .gyroX = calibSum.gyroX / count,
        .gyroY = calibSum.gyroY / count,
        .gyroZ = calibSum.gyroZ / count,
    };

    // 분산 = 제곱 평균 - 평균 제곱. 자이로는 0 근처라 float에서도 작은 분산이 남는다.
    const float averageGyro[K_CALIBRATION_AXIS_COUNT] = {average->gyroX, average->gyroY, average->gyroZ};
    float maxGyroStd = 0.0f;
    for (uint8_t axis = 0; axis < K_CALIBRATION_AXIS_COUNT; axis++)
    {
        const float variance = gyroSquareSum[axis] / count - averageGyro[axis] * averageGyro[axis];
        maxGyroStd = fmaxf(maxGyroStd, sqrtf(fmaxf(variance, 0.0f)));
    }
    KCalibration_Reset();
    if (maxGyroStd > K_CALIBRATION_STILL_GYRO_STD)
    {
        KLOG_WARN("moving (gyro std %d mrad/s), keep still", (int)(maxGyroStd * K_CALIBRATION_MILLI));
        return K_CALIBRATION_MOVING;
    }
    return K_CALIBRATION_DONE;
}

/* 기체의 아래 축 (0, 0, 1)을 보드가 잰 아래 방향 d로 돌리는 가장 짧은 회전이다: (1 + d·z, z × d)를 정규화 */
bool KCalibration_GetLevelTrim(const KImuData *average, KQuat *trim)
{
    const float norm = sqrtf(average->accX * average->accX + average->accY * average->accY +
                             average->accZ * average->accZ);
    if (norm <= 0.0f)
    {
        KLOG_WARN("level rejected: no gravity");
        return false;
    }
    // 가속도 센서는 중력을 받치는 힘(위쪽)을 재므로 부호를 바꿔 아래 방향으로 만든다.
    const float downX = -average->accX / norm;
    const float downY = -average->accY / norm;
    const float downZ = -average->accZ / norm;
    const float angleDeg = acosf(KMath_Clamp(downZ, -1.0f, 1.0f)) * K_MATH_RAD_TO_DEG;
    if (angleDeg > K_CALIBRATION_MAX_TRIM_DEG)
    {
        KLOG_WARN("level rejected: %d deg over limit", (int)lroundf(angleDeg));
        return false;
    }

    // 기울기 10도 이하라 w가 0이 되지 않는다.
    const KQuat shortest = {.w = 1.0f + downZ, .x = -downY, .y = downX, .z = 0.0f};
    *trim = KMath_QuatNormalize(&shortest);
    KLOG_INFO("LEVEL,%ld,%ld,%ld,%ld,angle=%ld", lroundf(trim->w * K_CALIBRATION_TRIM_SCALE),
              lroundf(trim->x * K_CALIBRATION_TRIM_SCALE), lroundf(trim->y * K_CALIBRATION_TRIM_SCALE),
              lroundf(trim->z * K_CALIBRATION_TRIM_SCALE), lroundf(angleDeg * K_CALIBRATION_CENTI));
    return true;
}
