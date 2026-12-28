#include "KFlight.h"

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "KControl.h"
#include "KDefine.h"
#include "KImu.h"
#include "KImuFilter.h"
#include "KLogger.h"
#include "task.h"

/* 자세 추정에는 정지 노이즈가 가장 낮은 BMI270을 쓴다. (BMI088 자이로 std 8~11, BMI270 4 mrad/s) */
#define K_FLIGHT_IMU            K_IMU_BMI270
#define K_FLIGHT_PERIOD_MS      1U
#define K_FLIGHT_MS_PER_SEC     1000.0f
#define K_FLIGHT_SAMPLE_HZ      (K_FLIGHT_MS_PER_SEC / K_FLIGHT_PERIOD_MS)
#define K_FLIGHT_DT             (1.0f / K_FLIGHT_SAMPLE_HZ)
/* ArduPilot 기본값(INS_GYRO_FILTER, INS_ACCEL_FILTER). 모터 진동(100Hz 이상)을 1/25 이하로 줄이고 약 10ms 늦어진다. */
#define K_FLIGHT_FILTER_HZ      20.0f
#define K_FLIGHT_CALIB_COUNT    1000U
#define K_FLIGHT_AXIS_COUNT     3
/* 보정 중 자이로 표준편차가 이보다 크면 움직인 것으로 보고 다시 모은다. (정지 때 BMI270은 4~5 mrad/s) */
#define K_FLIGHT_STILL_GYRO_STD 0.010f
#define K_FLIGHT_MILLI          1000.0f

/* 정지 보정 상태. 비행 태스크에서만 쓴다. */
static KImuData calibSum;
static float gyroSquareSum[K_FLIGHT_AXIS_COUNT];
static uint16_t calibCount;
/* 보정 때 잡은 자이로 오프셋. 제어기에 넘길 각속도에서 뺀다. */
static float gyroBias[K_FLIGHT_AXIS_COUNT];

/* 비행 태스크가 매 주기 복사해 두고 다른 태스크가 KFlight_GetState로 읽는다. 임계 구역으로 보호한다. */
static KFlightState sharedState;
/* CLI가 정하고 비행 태스크가 읽는 스로틀(0~1). 임계 구역으로 보호한다. */
static float sharedThrottle;

static void KFlight_ResetCalibration(void)
{
    memset(&calibSum, 0, sizeof(calibSum));
    memset(gyroSquareSum, 0, sizeof(gyroSquareSum));
    calibCount = 0;
}

/* 1초 동안 모은 정지 상태 평균으로 자이로 오프셋과 처음 기울기를 잡는다. 끝나면 true.
   보정 중에 기체를 만지면 오프셋이 틀어져 roll/pitch가 어긋나고 yaw가 계속 흐르므로, 자이로가 흔들렸으면 처음부터 다시 모은다. */
static bool KFlight_Calibrate(const KImuData *data)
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
    if (calibCount < K_FLIGHT_CALIB_COUNT)
    {
        return false;
    }

    const float count = (float)K_FLIGHT_CALIB_COUNT;
    const KImuData average = {
        .accX = calibSum.accX / count,
        .accY = calibSum.accY / count,
        .accZ = calibSum.accZ / count,
        .gyroX = calibSum.gyroX / count,
        .gyroY = calibSum.gyroY / count,
        .gyroZ = calibSum.gyroZ / count,
    };

    // 분산 = 제곱 평균 - 평균 제곱. 자이로는 0 근처라 float에서도 작은 분산이 남는다.
    const float averageGyro[K_FLIGHT_AXIS_COUNT] = {average.gyroX, average.gyroY, average.gyroZ};
    float maxGyroStd = 0.0f;
    for (uint8_t axis = 0; axis < K_FLIGHT_AXIS_COUNT; axis++)
    {
        const float variance = gyroSquareSum[axis] / count - averageGyro[axis] * averageGyro[axis];
        maxGyroStd = fmaxf(maxGyroStd, sqrtf(fmaxf(variance, 0.0f)));
    }
    KFlight_ResetCalibration();
    if (maxGyroStd > K_FLIGHT_STILL_GYRO_STD)
    {
        KLOG_WARN("moving (gyro std %d mrad/s), keep still", (int)(maxGyroStd * K_FLIGHT_MILLI));
        return false;
    }

    gyroBias[0] = average.gyroX;
    gyroBias[1] = average.gyroY;
    gyroBias[2] = average.gyroZ;
    KAttitude_Reset(&average);
    KControl_Reset();
    KImuFilter_Reset(K_FLIGHT_SAMPLE_HZ, K_FLIGHT_FILTER_HZ, &average);
    KLOG_INFO("attitude calibrated");
    return true;
}

/* 현재 자세에서 기울기만 없앤 자세(지금 heading 그대로 수평)를 구한다.
   q = heading ⊗ 기울기로 나누면 heading은 (w, 0, 0, z)를 정규화한 것이다. 오차에 yaw 성분이 생기지 않아 yaw는 각속도만 제어한다. */
static void KFlight_GetLevelAttitude(const KAttitudeQuat *attitude, KAttitudeQuat *level)
{
    const float norm = sqrtf(attitude->w * attitude->w + attitude->z * attitude->z);
    // 정확히 뒤집힌 자세에서만 0이 된다. heading을 알 수 없으므로 북쪽 수평을 목표로 한다.
    if (norm <= 0.0f)
    {
        *level = (KAttitudeQuat){.w = 1.0f};
        return;
    }
    *level = (KAttitudeQuat){.w = attitude->w / norm, .z = attitude->z / norm};
}

static void KFlight_Update(KFlightState *state)
{
    KImuData data;
    if (!KImu_Read(K_FLIGHT_IMU, &data))
    {
        state->failCount++;
        return;
    }
    if (!state->calibrated)
    {
        state->calibrated = KFlight_Calibrate(&data);
        return;
    }

    KImuFilter_Apply(&data);
    KAttitude_Update(&data, K_FLIGHT_DT);
    KAttitude_GetQuat(&state->attitude);

    taskENTER_CRITICAL();
    const float throttle = sharedThrottle;
    taskEXIT_CRITICAL();
    // 지금은 수평 유지만 목표로 한다. 목표 쿼터니언은 나중에 컨트롤러(Jetson)에서 받는다.
    KControlTarget target = {.throttle = throttle, .yawRate = 0.0f};
    KFlight_GetLevelAttitude(&state->attitude, &target.attitude);
    const float rate[K_FLIGHT_AXIS_COUNT] = {
        data.gyroX - gyroBias[0],
        data.gyroY - gyroBias[1],
        data.gyroZ - gyroBias[2],
    };
    float outputs[K_MOTOR_COUNT];
    float axisOutputs[K_FLIGHT_AXIS_COUNT];
    KControl_Update(&target, &state->attitude, rate, K_FLIGHT_DT, outputs, axisOutputs);
    for (uint8_t axis = 0; axis < K_FLIGHT_AXIS_COUNT; axis++)
    {
        state->axisOutputs[axis] =
            (int16_t)lroundf(axisOutputs[axis] * (float)(K_MOTOR_MAX_THROTTLE - K_MOTOR_IDLE_THROTTLE));
    }

    state->throttle = throttle;
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        // 모터 출력 0~1을 아이들~최대 DShot 값으로 바꾼다. 스로틀 0이면 정지(0)다.
        state->motorOutputs[motor] =
            throttle <= 0.0f ? 0U
                             : (uint16_t)lroundf(K_MOTOR_IDLE_THROTTLE +
                                                 outputs[motor] * (float)(K_MOTOR_MAX_THROTTLE - K_MOTOR_IDLE_THROTTLE));
    }
}

void KFlight_SetThrottle(const float throttle)
{
    taskENTER_CRITICAL();
    sharedThrottle = fminf(fmaxf(throttle, 0.0f), 1.0f);
    taskEXIT_CRITICAL();
}

void KFlight_GetState(KFlightState *state)
{
    taskENTER_CRITICAL();
    *state = sharedState;
    taskEXIT_CRITICAL();
}

void KFlight_Task(void *argument)
{
    (void)argument;

    KFlightState state = {0};
    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        KFlight_Update(&state);

        taskENTER_CRITICAL();
        sharedState = state;
        taskEXIT_CRITICAL();

        // 주기를 넘기면 기다리지 않고 바로 다음 주기를 실행해 따라잡는다. 적분은 1ms 간격으로 계속한다.
        if (xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(K_FLIGHT_PERIOD_MS)) == pdFALSE)
        {
            state.lateCount++;
        }
    }
}
