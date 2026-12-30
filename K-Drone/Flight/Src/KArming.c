#include "KArming.h"

#include <math.h>
#include <stddef.h>
#include "KMath.h"

/* ArduPilot은 기울기가 ANGLE_MAX(기본 30도) 이하일 때만 시동한다. 여유를 두어 25도로 한다. */
#define K_ARMING_MAX_ARM_TILT_DEG 25.0f
/* 이보다 기울면 뒤집혔거나 부딪힌 것으로 보고 모터를 멈춘다. */
#define K_ARMING_MAX_TILT_DEG     60.0f
/* 이 시간 동안 IMU를 읽지 못하면 멈춘다. 읽기 한 번이 타임아웃(10ms)까지 걸릴 수 있어 횟수로 세지 않는다.
   타임아웃 한 번으로는 멈추지 않게 그보다 길게 둔다. */
#define K_ARMING_IMU_TIMEOUT_MS   20U
/* 스로틀 입력(나중에는 ESP32 조종 프레임)이 이 시간 동안 없으면 멈춘다. */
#define K_ARMING_INPUT_TIMEOUT_MS 500U
/* 시동 뒤 스로틀 0이 이어지면 자동으로 해제한다. (ArduPilot DISARM_DELAY는 10초) */
#define K_ARMING_DISARM_DELAY_MS  15000U
/* 배터리 잔량이 이보다 적으면 시동하지 않는다. */
#define K_ARMING_MIN_BATTERY_PERCENT 20U

/* 기체 z축이 아래 방향과 이루는 각. 기체→NED 회전 행렬의 (z, z) 성분이 cos(기울기) = 1 - 2(x² + y²)다. */
static float KArming_GetTiltDeg(const KQuat *attitude)
{
    const float cosTilt = 1.0f - 2.0f * (attitude->x * attitude->x + attitude->y * attitude->y);
    // 계산 오차로 ±1을 살짝 넘으면 acosf가 NaN이 되므로 자른다.
    return acosf(KMath_Clamp(cosTilt, -1.0f, 1.0f)) * K_MATH_RAD_TO_DEG;
}

const char *KArming_CheckArm(const KArmingInput *input)
{
    if (input->state != K_ARM_DISARMED)
    {
        return "already armed";
    }
    if (!input->calibrated)
    {
        return "not calibrated";
    }
    if (input->leveling)
    {
        return "leveling";
    }
    if (input->imuFailing)
    {
        return "IMU read fail";
    }
    if (KArming_GetTiltDeg(&input->attitude) > K_ARMING_MAX_ARM_TILT_DEG)
    {
        return "too tilted";
    }
    if (input->throttle > 0.0f)
    {
        return "throttle not zero";
    }
    if (input->battery == K_BATTERY_NOT_DETECTED)
    {
        return "battery not detected";
    }
    if (input->battery != K_BATTERY_OK)
    {
        return "battery low";
    }
    if (input->batteryPercent < K_ARMING_MIN_BATTERY_PERCENT)
    {
        return "battery remaining too low";
    }
    return NULL;
}

const char *KArming_CheckDisarm(const KArmingInput *input)
{
    if (input->imuAgeMs >= K_ARMING_IMU_TIMEOUT_MS)
    {
        return "IMU read fail";
    }
    if (input->throttleAgeMs > K_ARMING_INPUT_TIMEOUT_MS)
    {
        return "throttle input timeout";
    }
    if (KArming_GetTiltDeg(&input->attitude) > K_ARMING_MAX_TILT_DEG)
    {
        return "tilt limit";
    }
    if (input->state == K_ARM_ARMED && input->zeroThrottleMs >= K_ARMING_DISARM_DELAY_MS)
    {
        return "throttle zero timeout";
    }
    return NULL;
}
