#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAttitude.h"
#include "KMotor.h"

/* 목표값. roll/pitch는 각도(rad), yaw는 회전 속도(rad/s). 축 방향은 KAttitudeEuler와 같다. */
typedef struct
{
    float throttle; // 0~1
    float roll;
    float pitch;
    float yawRate;
} KControlTarget;

/* 적분값을 비운다. */
void KControl_Reset(void);

/* 각도 P → 각속도 PID → Quad X 믹서. rate는 오프셋을 뺀 기체 각속도(rad/s, x y z)다.
   outputs는 M1~M4 모터 출력(0~1)이다. axisOutputs는 roll, pitch, yaw 축이 모터에 더하고 뺀 크기(모터 출력 단위)로,
   믹서 계수가 +1인 모터에 더하고 -1인 모터에서 뺀다. 스로틀이 0이면 모두 0이고 적분을 비운다. */
void KControl_Update(const KControlTarget *target, const KAttitudeEuler *euler, const float rate[3], float dt,
                     float outputs[K_MOTOR_COUNT], float axisOutputs[3]);
