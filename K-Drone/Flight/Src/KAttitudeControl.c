#include "KAttitudeControl.h"

#include <math.h>
#include <string.h>
#include "KMath.h"

#define K_ATT_CONTROL_AXIS_COUNT 3
#define K_ATT_CONTROL_ROLL       0
#define K_ATT_CONTROL_PITCH      1
#define K_ATT_CONTROL_YAW        2

/* 게인 초기값은 ArduPilot Copter 기본값이다. (ATC_ANG_RLL_P, ATC_RAT_RLL_P/I/D/IMAX, ATC_RAT_YAW_P/I)
   각속도 PID 출력은 모터 출력(0~1) 단위다. 테더 시험에서 조정한다. */
#define K_ATT_CONTROL_ANGLE_P     4.5f
#define K_ATT_CONTROL_RP_P        0.135f
#define K_ATT_CONTROL_RP_I        0.135f
#define K_ATT_CONTROL_RP_D        0.0036f
#define K_ATT_CONTROL_YAW_P       0.18f
#define K_ATT_CONTROL_YAW_I       0.018f
#define K_ATT_CONTROL_YAW_D       0.0f
#define K_ATT_CONTROL_IMAX        0.5f
/* D항은 미분이 노이즈를 키우므로 한 번 더 거른다. (ATC_RAT_RLL_FLTD 기본값) */
#define K_ATT_CONTROL_D_FILTER_HZ 20.0f
/* 각도 오차가 커도 이 각속도(약 200도/s) 이상은 요구하지 않는다. */
#define K_ATT_CONTROL_MAX_RATE    3.5f
/* ArduPilot처럼 축별 믹서 계수의 최댓값을 0.5로 맞춘다. 한 축 출력 1이 모터 출력 ±0.5가 된다. */
#define K_ATT_CONTROL_MIX_SCALE   0.5f
#define K_ATT_CONTROL_TWO_PI      6.28318531f
/* 자세 유지를 위해 스로틀을 올릴 수 있는 정도. 0이면 스로틀 우선, 1이면 제자리 비행 스로틀까지 올린다.
   (ATC_THR_MIX_MAN 기본값, 수동 스로틀) */
#define K_ATT_CONTROL_THROTTLE_MIX 0.1f
/* 다른 축이 출력 폭을 다 써도 yaw에 남겨 두는 최소 폭 (MOT_YAW_HEADROOM 기본값 200 = 0.2) */
#define K_ATT_CONTROL_YAW_HEADROOM 0.2f
/* roll, pitch, yaw가 위아래로 가장 넓게 쓸 수 있는 스로틀 (출력 0~1의 가운데) */
#define K_ATT_CONTROL_BEST_RPY_THROTTLE 0.5f

/* 축별 계수 (roll, pitch, yaw). 실제 배치: M1 뒤왼쪽 반시계, M2 앞왼쪽 시계, M3 뒤오른쪽 시계, M4 앞오른쪽 반시계.
   roll +(오른쪽 내려감)는 왼쪽을, pitch +(기수 올라감)는 앞을, yaw +(시계)는 반시계 모터를 세게 돌려 만든다. */
static const float MIX[K_MOTOR_COUNT][K_ATT_CONTROL_AXIS_COUNT] = {
    {+1.0f, -1.0f, +1.0f},
    {+1.0f, +1.0f, -1.0f},
    {-1.0f, -1.0f, -1.0f},
    {-1.0f, +1.0f, +1.0f},
};

typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float lastError;
    float derivative;
    bool hasLastError;
} KAttitudeControlPid;

static KAttitudeControlPid pids[K_ATT_CONTROL_AXIS_COUNT];
/* 직전 주기 믹서의 출력 한계 표시 (ArduPilot motors->limit) */
static uint8_t limits;

/* limited면 출력 한계에 걸린 축이다. 적분이 더 커지지 않게, 오차가 적분을 줄이는 쪽일 때만 더한다. (AC_PID::update_i) */
static float KAttitudeControl_UpdatePid(KAttitudeControlPid *pid, const float error, const float dt,
                                        const bool integrate, const bool limited)
{
    if (!integrate)
    {
        pid->integral = 0.0f;
    }
    else if (!limited || pid->integral * error < 0.0f)
    {
        pid->integral = KMath_Clamp(pid->integral + pid->ki * error * dt, -K_ATT_CONTROL_IMAX, K_ATT_CONTROL_IMAX);
    }
    if (pid->hasLastError)
    {
        const float rawDerivative = (error - pid->lastError) / dt;
        const float alpha = dt / (dt + 1.0f / (K_ATT_CONTROL_TWO_PI * K_ATT_CONTROL_D_FILTER_HZ));
        pid->derivative += alpha * (rawDerivative - pid->derivative);
    }
    pid->lastError = error;
    pid->hasLastError = true;
    return pid->kp * error + pid->integral + pid->kd * pid->derivative;
}

/* 현재 자세에서 목표 자세로 가는 회전을 기체 좌표의 회전 벡터(축 × 각도, rad)로 구한다.
   오차 쿼터니언 = 현재⁻¹ ⊗ 목표. 오일러 각 차이와 달리 큰 각도에서도 축이 섞이지 않고 yaw ±180° 경계가 없다. */
static void KAttitudeControl_GetAttitudeError(const KQuat *current, const KQuat *target, float error[3])
{
    const KQuat inverse = KMath_QuatConjugate(current);
    const KQuat errorQuat = KMath_QuatMultiply(&inverse, target);
    // 회전 벡터의 x, y, z가 그대로 roll, pitch, yaw 축 오차다.
    KMath_QuatToRotationVector(&errorQuat, error);
}

/* ArduPilot AP_MotorsMatrix::output_armed_stabilizing와 같은 순서로 모터 출력을 만든다. 스로틀보다 자세를 우선한다.
   1. 모터가 0이나 1에 닿기 전까지 남은 폭만큼만 yaw를 넣는다. (최소 K_ATT_CONTROL_YAW_HEADROOM)
   2. roll, pitch, yaw가 출력 폭에 다 들어가지 않으면 세 축을 같은 비율로 줄인다.
   3. 가장 낮은 모터가 0 아래면 스로틀을 올리고(제자리 비행 스로틀 쪽으로 믹스만큼까지), 가장 높은 모터가 1을 넘으면 낮춘다.
   axisOutputs는 실제로 넣은 크기로 바꾸고, 다 넣지 못한 축의 한계 표시를 돌려준다. */
static uint8_t KAttitudeControl_Mix(const float throttle, float axisOutputs[K_ATT_CONTROL_AXIS_COUNT],
                                    float outputs[K_MOTOR_COUNT])
{
    uint8_t newLimits = 0U;
    // 자세를 지키려고 스로틀을 올릴 수 있는 평균 출력의 상한
    const float throttleAvgMax = KMath_Clamp(
        throttle * (1.0f - K_ATT_CONTROL_THROTTLE_MIX) + K_ATT_CONTROL_HOVER_THROTTLE * K_ATT_CONTROL_THROTTLE_MIX,
        throttle, 1.0f);
    const float bestRpyThrottle = fminf(K_ATT_CONTROL_BEST_RPY_THROTTLE, throttleAvgMax);

    float rpy[K_MOTOR_COUNT];
    float yaw = axisOutputs[K_ATT_CONTROL_YAW];
    float yawAllowed = 1.0f;
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        rpy[motor] = MIX[motor][K_ATT_CONTROL_ROLL] * axisOutputs[K_ATT_CONTROL_ROLL] +
                     MIX[motor][K_ATT_CONTROL_PITCH] * axisOutputs[K_ATT_CONTROL_PITCH];
        // yaw가 이 모터를 올리면 1까지, 내리면 0까지 남은 폭
        const float rpThrottle = bestRpyThrottle + rpy[motor];
        const float room = yaw * MIX[motor][K_ATT_CONTROL_YAW] > 0.0f ? 1.0f - rpThrottle : rpThrottle;
        yawAllowed = fminf(yawAllowed, fmaxf(room, 0.0f) / fabsf(MIX[motor][K_ATT_CONTROL_YAW]));
    }
    yawAllowed = fmaxf(yawAllowed, K_ATT_CONTROL_YAW_HEADROOM);
    if (fabsf(yaw) > yawAllowed)
    {
        yaw = KMath_Clamp(yaw, -yawAllowed, yawAllowed);
        newLimits |= K_ATT_CONTROL_LIMIT_YAW;
    }

    float rpyLow = 1.0f;
    float rpyHigh = -1.0f;
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        rpy[motor] += MIX[motor][K_ATT_CONTROL_YAW] * yaw;
        rpyLow = fminf(rpyLow, rpy[motor]);
        rpyHigh = fmaxf(rpyHigh, rpy[motor]);
    }

    // 폭이 1을 넘거나, 스로틀을 상한까지 올려도 가장 낮은 모터가 0 아래면 세 축을 같은 비율로 줄인다.
    float rpyScale = 1.0f;
    if (rpyHigh - rpyLow > 1.0f)
    {
        rpyScale = 1.0f / (rpyHigh - rpyLow);
    }
    if (throttleAvgMax + rpyLow < 0.0f)
    {
        rpyScale = fminf(rpyScale, -throttleAvgMax / rpyLow);
    }
    rpyLow *= rpyScale;
    rpyHigh *= rpyScale;

    // 가장 낮은 모터가 0이 되는 스로틀을 기준으로, 원하는 스로틀에 얼마나 가까이 갈 수 있는지 정한다.
    const float baseThrottle = -rpyLow;
    float throttleAdjust = throttle - baseThrottle;
    if (rpyScale < 1.0f)
    {
        newLimits |= K_ATT_CONTROL_LIMIT_ROLL | K_ATT_CONTROL_LIMIT_PITCH | K_ATT_CONTROL_LIMIT_YAW;
        throttleAdjust = 0.0f;
    }
    else if (throttleAdjust < 0.0f)
    {
        // 원하는 스로틀로는 가장 낮은 모터가 0 아래가 되므로 스로틀을 올린 채로 둔다.
        throttleAdjust = 0.0f;
    }
    else if (throttleAdjust > 1.0f - (baseThrottle + rpyHigh))
    {
        // 원하는 스로틀로는 가장 높은 모터가 1을 넘으므로 스로틀을 낮춘다.
        throttleAdjust = 1.0f - (baseThrottle + rpyHigh);
    }

    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        // 계산 오차로 범위를 살짝 넘지 않게 자른다.
        outputs[motor] = KMath_Clamp(baseThrottle + throttleAdjust + rpyScale * rpy[motor], 0.0f, 1.0f);
    }
    axisOutputs[K_ATT_CONTROL_ROLL] *= rpyScale;
    axisOutputs[K_ATT_CONTROL_PITCH] *= rpyScale;
    axisOutputs[K_ATT_CONTROL_YAW] = yaw * rpyScale;
    return newLimits;
}

void KAttitudeControl_Reset(void)
{
    memset(pids, 0, sizeof(pids));
    limits = 0U;
    pids[K_ATT_CONTROL_ROLL].kp = K_ATT_CONTROL_RP_P;
    pids[K_ATT_CONTROL_ROLL].ki = K_ATT_CONTROL_RP_I;
    pids[K_ATT_CONTROL_ROLL].kd = K_ATT_CONTROL_RP_D;
    pids[K_ATT_CONTROL_PITCH] = pids[K_ATT_CONTROL_ROLL];
    pids[K_ATT_CONTROL_YAW].kp = K_ATT_CONTROL_YAW_P;
    pids[K_ATT_CONTROL_YAW].ki = K_ATT_CONTROL_YAW_I;
    pids[K_ATT_CONTROL_YAW].kd = K_ATT_CONTROL_YAW_D;
}

uint8_t KAttitudeControl_Update(const KAttitudeControlTarget *target, const KQuat *attitude, const float rate[3],
                                const float dt, float outputs[K_MOTOR_COUNT], float axisOutputs[3])
{
    // 스로틀 0이면 출력 없이 미분 필터까지 모두 비운다. 이륙 전 적분은 target->integrate로 막는다.
    if (target->throttle <= 0.0f)
    {
        KAttitudeControl_Reset();
        memset(outputs, 0, sizeof(float) * K_MOTOR_COUNT);
        memset(axisOutputs, 0, sizeof(float) * K_ATT_CONTROL_AXIS_COUNT);
        return 0U;
    }

    // TODO: 기울기와 heading 오차를 한 벡터로 다룬다, heading 유지를 넣으면 큰 yaw 오차가 기울기 보정을 방해하지 않게 나눈다
    float error[K_ATT_CONTROL_AXIS_COUNT];
    KAttitudeControl_GetAttitudeError(attitude, &target->attitude, error);
    for (uint8_t axis = 0; axis < K_ATT_CONTROL_AXIS_COUNT; axis++)
    {
        float rateTarget =
            KMath_Clamp(K_ATT_CONTROL_ANGLE_P * error[axis], -K_ATT_CONTROL_MAX_RATE, K_ATT_CONTROL_MAX_RATE);
        if (axis == K_ATT_CONTROL_YAW)
        {
            rateTarget += target->yawRate;
        }
        // ArduPilot처럼 직전 주기의 출력 한계를 쓴다.
        const bool limited = (limits & (1U << axis)) != 0U;
        const float pidOutput =
            KAttitudeControl_UpdatePid(&pids[axis], rateTarget - rate[axis], dt, target->integrate, limited);
        axisOutputs[axis] = K_ATT_CONTROL_MIX_SCALE * pidOutput;
    }

    limits = KAttitudeControl_Mix(KMath_Clamp(target->throttle, 0.0f, 1.0f), axisOutputs, outputs);
    return limits;
}
