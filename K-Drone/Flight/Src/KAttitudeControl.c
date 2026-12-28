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

static float KAttitudeControl_UpdatePid(KAttitudeControlPid *pid, const float error, const float dt,
                                        const bool integrate)
{
    pid->integral = !integrate ? 0.0f
                               : KMath_Clamp(pid->integral + pid->ki * error * dt, -K_ATT_CONTROL_IMAX,
                                                        K_ATT_CONTROL_IMAX);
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

void KAttitudeControl_Reset(void)
{
    memset(pids, 0, sizeof(pids));
    pids[K_ATT_CONTROL_ROLL].kp = K_ATT_CONTROL_RP_P;
    pids[K_ATT_CONTROL_ROLL].ki = K_ATT_CONTROL_RP_I;
    pids[K_ATT_CONTROL_ROLL].kd = K_ATT_CONTROL_RP_D;
    pids[K_ATT_CONTROL_PITCH] = pids[K_ATT_CONTROL_ROLL];
    pids[K_ATT_CONTROL_YAW].kp = K_ATT_CONTROL_YAW_P;
    pids[K_ATT_CONTROL_YAW].ki = K_ATT_CONTROL_YAW_I;
    pids[K_ATT_CONTROL_YAW].kd = K_ATT_CONTROL_YAW_D;
}

void KAttitudeControl_Update(const KAttitudeControlTarget *target, const KQuat *attitude, const float rate[3],
                             const float dt, float outputs[K_MOTOR_COUNT], float axisOutputs[3])
{
    /* 축별 계수 (roll, pitch, yaw). 실제 배치: M1 뒤왼쪽 반시계, M2 앞왼쪽 시계, M3 뒤오른쪽 시계, M4 앞오른쪽 반시계.
       roll +(오른쪽 내려감)는 왼쪽을, pitch +(기수 올라감)는 앞을, yaw +(시계)는 반시계 모터를 세게 돌려 만든다. */
    static const float MIX[K_MOTOR_COUNT][K_ATT_CONTROL_AXIS_COUNT] = {
        {+1.0f, -1.0f, +1.0f},
        {+1.0f, +1.0f, -1.0f},
        {-1.0f, -1.0f, -1.0f},
        {-1.0f, +1.0f, +1.0f},
    };

    // 스로틀 0이면 출력 없이 미분 필터까지 모두 비운다. 이륙 전 적분은 target->integrate로 막는다.
    if (target->throttle <= 0.0f)
    {
        KAttitudeControl_Reset();
        memset(outputs, 0, sizeof(float) * K_MOTOR_COUNT);
        memset(axisOutputs, 0, sizeof(float) * K_ATT_CONTROL_AXIS_COUNT);
        return;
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
        const float pidOutput = KAttitudeControl_UpdatePid(&pids[axis], rateTarget - rate[axis], dt, target->integrate);
        axisOutputs[axis] = K_ATT_CONTROL_MIX_SCALE * pidOutput;
    }

    // TODO: 0~1을 넘는 출력은 자르기만 한다, 테더 시험 전에 자세를 우선하도록 스로틀을 낮추는 처리를 추가
    for (uint8_t motor = 0; motor < K_MOTOR_COUNT; motor++)
    {
        float mixed = 0.0f;
        for (uint8_t axis = 0; axis < K_ATT_CONTROL_AXIS_COUNT; axis++)
        {
            mixed += MIX[motor][axis] * axisOutputs[axis];
        }
        outputs[motor] = KMath_Clamp(target->throttle + mixed, 0.0f, 1.0f);
    }
}
