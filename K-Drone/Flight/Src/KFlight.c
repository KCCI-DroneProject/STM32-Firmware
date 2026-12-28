#include "KFlight.h"

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "KAttitudeControl.h"
#include "KDefine.h"
#include "KImu.h"
#include "KImuFilter.h"
#include "KLogger.h"
#include "task.h"

/* 자세 추정에는 정지 노이즈가 가장 낮은 BMI270을 쓴다. (BMI088 자이로 std 8~11, BMI270 4 mrad/s) */
#define K_FLIGHT_IMU            K_IMU_BMI270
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
#define K_FLIGHT_PERCENT        100.0f

/* 정지 보정 상태. 비행 태스크에서만 쓴다. */
static KImuData calibSum;
static float gyroSquareSum[K_FLIGHT_AXIS_COUNT];
static uint16_t calibCount;
/* 보정 때 잡은 자이로 오프셋. 제어기에 넘길 각속도에서 뺀다. */
static float gyroBias[K_FLIGHT_AXIS_COUNT];

/* 비행 태스크(KFlight_Update)만 쓰고 고치는 상태 */
static KFlightState flightState;
/* 비행 태스크가 매 주기 복사해 두고 다른 태스크가 KFlight_GetState로 읽는다. 임계 구역으로 보호한다. */
static KFlightState sharedState;
/* CLI(나중에는 ESP32 입력)가 정하고 비행 태스크가 읽는 값. 임계 구역으로 보호한다. */
static float sharedThrottle;            // 0~1
static TickType_t sharedThrottleTick;   // 마지막 스로틀 입력 시각
static bool sharedArmRequest;
static bool sharedDisarmRequest;

/* 시동 처리 상태. 비행 태스크에서만 쓴다. */
static uint16_t imuFailStreak;
static TickType_t zeroThrottleStart; // ARMED에서 스로틀 0이 시작된 시각
static bool armPending;              // 모터 뮤텍스를 못 잡아 다음 주기에 다시 시동한다
static bool stopPending;             // 모터 뮤텍스를 못 잡아 다음 주기에 다시 정지한다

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
    KAttitudeControl_Reset();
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

/* IMU를 읽어 자세와 모터 출력을 계산한다. 이번 주기에 출력을 새로 계산했으면 true. */
static bool KFlight_Compute(KFlightState *state, const float throttle)
{
    KImuData data;
    if (!KImu_Read(K_FLIGHT_IMU, &data))
    {
        state->failCount++;
        imuFailStreak++;
        return false;
    }
    imuFailStreak = 0;
    if (!state->calibrated)
    {
        state->calibrated = KFlight_Calibrate(&data);
        return false;
    }

    KImuFilter_Apply(&data);
    KAttitude_Update(&data, K_FLIGHT_DT);
    KAttitude_GetQuat(&state->attitude);

    // 지금은 수평 유지만 목표로 한다. 목표 쿼터니언은 나중에 컨트롤러(Jetson)에서 받는다.
    KAttitudeControlTarget target = {.throttle = throttle, .yawRate = 0.0f};
    KFlight_GetLevelAttitude(&state->attitude, &target.attitude);
    const float rate[K_FLIGHT_AXIS_COUNT] = {
        data.gyroX - gyroBias[0],
        data.gyroY - gyroBias[1],
        data.gyroZ - gyroBias[2],
    };
    float outputs[K_MOTOR_COUNT];
    float axisOutputs[K_FLIGHT_AXIS_COUNT];
    KAttitudeControl_Update(&target, &state->attitude, rate, K_FLIGHT_DT, outputs, axisOutputs);
    for (uint8_t axis = 0; axis < K_FLIGHT_AXIS_COUNT; axis++)
    {
        state->axisOutputs[axis] =
            (int16_t)lroundf(axisOutputs[axis] * (float)(K_MOTOR_MAX_THROTTLE - K_MOTOR_IDLE_THROTTLE));
    }

    state->throttle = throttle;
    // 시동 중에는 스로틀 0에서도 모두 아이들로 돈다. (ArduPilot MOT_SPIN_ARM) 해제 중 스로틀 0은 정지(0)로 표시한다.
    const bool spinning = state->armState != K_ARM_DISARMED || throttle > 0.0f;
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        // 모터 출력 0~1을 아이들~최대 DShot 값으로 바꾼다.
        state->motorOutputs[motor] =
            !spinning ? 0U
                      : (uint16_t)lroundf(K_MOTOR_IDLE_THROTTLE +
                                          outputs[motor] * (float)(K_MOTOR_MAX_THROTTLE - K_MOTOR_IDLE_THROTTLE));
    }
    return true;
}

static uint32_t KFlight_ElapsedMs(const TickType_t now, const TickType_t since)
{
    return (uint32_t)((now - since) * portTICK_PERIOD_MS);
}

static void KFlight_Disarm(KFlightState *state, const char *reason)
{
    state->armState = K_ARM_DISARMED;
    armPending = false;
    stopPending = !KMotor_RequestStop();
    // 다시 시동할 때 이전 스로틀로 바로 뜨지 않게 비운다.
    taskENTER_CRITICAL();
    sharedThrottle = 0.0f;
    taskEXIT_CRITICAL();
    KLOG_WARN("disarmed: %s", reason);
}

/* 시동 요청을 검사해 모터 연속 모드를 시작한다. 뮤텍스를 못 잡으면 다음 주기에 다시 한다. */
static void KFlight_TryArm(KFlightState *state, const KArmingInput *input, const TickType_t now)
{
    const char *reason = KArming_CheckArm(input);
    if (reason != NULL)
    {
        armPending = false;
        KLOG_WARN("arm rejected: %s", reason);
        return;
    }
    switch (KMotor_TryArm())
    {
    case K_MOTOR_TRY_OK:
        armPending = false;
        state->armState = K_ARM_ARMING;
        zeroThrottleStart = now;
        KLOG_INFO("arming, motors idle");
        break;
    case K_MOTOR_TRY_BUSY:
        break;
    case K_MOTOR_TRY_REJECTED:
    default:
        armPending = false;
        KLOG_WARN("arm rejected: motor busy");
        break;
    }
}

/* 시동 상태를 바꾸고, 시동 중이면 계산한 출력을 모터로 보낸다. */
static void KFlight_UpdateArming(KFlightState *state, const bool updated, const bool armRequest,
                                 const bool disarmRequest, const float throttle, const TickType_t throttleTick)
{
    const TickType_t now = xTaskGetTickCount();
    if (stopPending)
    {
        stopPending = !KMotor_RequestStop();
    }
    if (disarmRequest)
    {
        armPending = false;
        if (state->armState != K_ARM_DISARMED)
        {
            KFlight_Disarm(state, "command");
        }
        return;
    }
    if (state->armState != K_ARM_ARMED || throttle > 0.0f)
    {
        zeroThrottleStart = now;
    }
    const KArmingInput input = {
        .state = state->armState,
        .calibrated = state->calibrated,
        .imuFailStreak = imuFailStreak,
        .attitude = state->attitude,
        .throttle = throttle,
        .throttleAgeMs = KFlight_ElapsedMs(now, throttleTick),
        .zeroThrottleMs = KFlight_ElapsedMs(now, zeroThrottleStart),
    };

    if (state->armState == K_ARM_DISARMED)
    {
        armPending = armPending || armRequest;
        if (armPending)
        {
            KFlight_TryArm(state, &input, now);
        }
        return;
    }

    const char *reason = KArming_CheckDisarm(&input);
    if (reason != NULL)
    {
        KFlight_Disarm(state, reason);
        return;
    }
    // IMU를 못 읽은 주기에는 보내지 않는다. 연속으로 실패하면 위에서 해제하고, 그 사이는 모터 link timeout이 지킨다.
    if (!updated)
    {
        return;
    }
    bool running = false;
    switch (KMotor_TryDriveOutputs(state->motorOutputs, &running))
    {
    case K_MOTOR_TRY_OK:
        if (running && state->armState == K_ARM_ARMING)
        {
            state->armState = K_ARM_ARMED;
            zeroThrottleStart = now;
            KLOG_INFO("armed");
        }
        break;
    case K_MOTOR_TRY_BUSY:
        break;
    case K_MOTOR_TRY_REJECTED:
    default:
        // USB 닫힘(Debug), link timeout, CLI motor stop 등으로 모터 쪽이 먼저 멈췄다.
        KFlight_Disarm(state, "motor stopped");
        break;
    }
}

void KFlight_SetThrottle(const float throttle)
{
    const float maxThrottle = (float)K_FLIGHT_MAX_THROTTLE_PERCENT / K_FLIGHT_PERCENT;
    taskENTER_CRITICAL();
    sharedThrottle = fminf(fmaxf(throttle, 0.0f), maxThrottle);
    sharedThrottleTick = xTaskGetTickCount();
    taskEXIT_CRITICAL();
}

void KFlight_RequestArm(void)
{
    taskENTER_CRITICAL();
    sharedArmRequest = true;
    sharedThrottleTick = xTaskGetTickCount();
    taskEXIT_CRITICAL();
}

void KFlight_RequestDisarm(void)
{
    taskENTER_CRITICAL();
    sharedDisarmRequest = true;
    taskEXIT_CRITICAL();
}

bool KFlight_IsArmed(void)
{
    taskENTER_CRITICAL();
    const bool armed = sharedState.armState != K_ARM_DISARMED;
    taskEXIT_CRITICAL();
    return armed;
}

void KFlight_GetState(KFlightState *state)
{
    taskENTER_CRITICAL();
    *state = sharedState;
    taskEXIT_CRITICAL();
}

void KFlight_Update(void)
{
    taskENTER_CRITICAL();
    const float inputThrottle = sharedThrottle;
    const TickType_t throttleTick = sharedThrottleTick;
    const bool armRequest = sharedArmRequest;
    const bool disarmRequest = sharedDisarmRequest;
    sharedArmRequest = false;
    sharedDisarmRequest = false;
    taskEXIT_CRITICAL();

    // ESC 준비(ARMING) 중에는 아이들만 보낼 수 있으므로 제어기도 스로틀 0으로 계산한다.
    const float throttle = flightState.armState == K_ARM_ARMING ? 0.0f : inputThrottle;
    const bool updated = KFlight_Compute(&flightState, throttle);
    KFlight_UpdateArming(&flightState, updated, armRequest, disarmRequest, inputThrottle, throttleTick);

    taskENTER_CRITICAL();
    sharedState = flightState;
    taskEXIT_CRITICAL();
}

void KFlight_CountLate(void)
{
    flightState.lateCount++;
}
