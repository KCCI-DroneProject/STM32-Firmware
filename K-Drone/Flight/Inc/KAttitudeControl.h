#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAttitude.h"
#include "KMotor.h"

// TODO: 제자리 비행 스로틀을 모르므로 ArduPilot 기본값(MOT_THST_HOVER)을 쓴다, 테더 시험에서 재면 그 값으로 바꾼다
#define K_ATT_CONTROL_HOVER_THROTTLE 0.35f

/* 출력 한계 표시. 믹서가 그 축 출력을 다 내지 못했으면 켜지고, 다음 주기에 그 축 적분이 커지지 않는다. */
#define K_ATT_CONTROL_LIMIT_ROLL  0x01U
#define K_ATT_CONTROL_LIMIT_PITCH 0x02U
#define K_ATT_CONTROL_LIMIT_YAW   0x04U

/* 목표값. 목표 자세는 쿼터니언으로 받는다. (조종 입력의 변환은 컨트롤러(Jetson)가 한다)
   yawRate(rad/s)는 목표 heading이 도는 속도로, 기체 z축 각속도 목표에 그대로 더한다. */
typedef struct
{
    float throttle; // 0~1
    KQuat attitude;
    float yawRate;
    bool integrate; // false면 적분을 0으로 둔다. 바닥에 있는 동안 쌓이지 않게 이륙 전에는 false로 준다
} KAttitudeControlTarget;

/* 적분값과 출력 한계 표시를 비운다. */
void KAttitudeControl_Reset(void);

/* 자세 오차 P → 각속도 PID → Quad X 믹서. attitude는 현재 자세, rate는 오프셋을 뺀 기체 각속도(rad/s, x y z)다.
   outputs는 M1~M4 모터 출력(0~1)이다. axisOutputs는 roll, pitch, yaw 축이 모터에 실제로 더하고 뺀 크기(모터 출력 단위)로,
   믹서 계수가 +1인 모터에 더하고 -1인 모터에서 뺀다. 출력 한계에 걸리면 줄인 값이다.
   스로틀이 0이면 모두 0이고 적분을 비운다. 출력 한계 표시(K_ATT_CONTROL_LIMIT_*)를 돌려준다. */
uint8_t KAttitudeControl_Update(const KAttitudeControlTarget *target, const KQuat *attitude, const float rate[3],
                                float dt, float outputs[K_MOTOR_COUNT], float axisOutputs[3]);
