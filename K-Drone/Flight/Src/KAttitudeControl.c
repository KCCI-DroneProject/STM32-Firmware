#include "KAttitudeControl.h"

#include <math.h>
#include <string.h>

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
/* 오차 회전의 벡터 부분이 이보다 작으면 각도/길이 비를 작은 각 극한값 2로 둔다. (0으로 나누기 방지) */
#define K_ATT_CONTROL_MIN_ERROR_NORM 1.0e-6f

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

static float KAttitudeControl_Clamp(const float value, const float min, const float max)
{
    return fminf(fmaxf(value, min), max);
}

static float KAttitudeControl_UpdatePid(KAttitudeControlPid *pid, const float error, const float dt,
                                        const bool integrate)
{
    pid->integral = !integrate ? 0.0f
                               : KAttitudeControl_Clamp(pid->integral + pid->ki * error * dt, -K_ATT_CONTROL_IMAX,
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
static void KAttitudeControl_GetAttitudeError(const KAttitudeQuat *current, const KAttitudeQuat *target, float error[3])
{
    const float cw = current->w;
    const float cx = -current->x;
    const float cy = -current->y;
    const float cz = -current->z;
    float ew = cw * target->w - cx * target->x - cy * target->y - cz * target->z;
    float ex = cw * target->x + cx * target->w + cy * target->z - cz * target->y;
    float ey = cw * target->y + cy * target->w + cz * target->x - cx * target->z;
    float ez = cw * target->z + cz * target->w + cx * target->y - cy * target->x;

    // q와 -q는 같은 자세다. w가 음수면 반대로 크게 도는 쪽이므로 짧은 쪽(180° 이하)으로 뒤집는다.
    if (ew < 0.0f)
    {
        ew = -ew;
        ex = -ex;
        ey = -ey;
        ez = -ez;
    }
    const float norm = sqrtf(ex * ex + ey * ey + ez * ez);
    const float scale = norm > K_ATT_CONTROL_MIN_ERROR_NORM ? 2.0f * atan2f(norm, ew) / norm : 2.0f;
    error[K_ATT_CONTROL_ROLL] = scale * ex;
    error[K_ATT_CONTROL_PITCH] = scale * ey;
    error[K_ATT_CONTROL_YAW] = scale * ez;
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

void KAttitudeControl_Update(const KAttitudeControlTarget *target, const KAttitudeQuat *attitude, const float rate[3],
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
        float rateTarget = KAttitudeControl_Clamp(K_ATT_CONTROL_ANGLE_P * error[axis], -K_ATT_CONTROL_MAX_RATE, K_ATT_CONTROL_MAX_RATE);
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
        outputs[motor] = KAttitudeControl_Clamp(target->throttle + mixed, 0.0f, 1.0f);
    }
}
