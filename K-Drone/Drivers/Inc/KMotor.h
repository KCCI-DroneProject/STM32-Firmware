#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "KDefine.h"

#define K_MOTOR_MAX_MS 50000U
#define K_MOTOR_MIN_THROTTLE 48U
#define K_MOTOR_MAX_THROTTLE 2047U
#define K_MOTOR_IDLE_THROTTLE 148U

/* 앱 태스크 전용. M1~M4 순서로 정지(0) 또는 DShot 값(48~2047)을 지정한다.
 * 준비 후 지정 시간 동안 출력한다. 실행 중 재호출하면 네 값과 유지 시간을 갱신한다. */
bool KMotor_SetOutputs(const uint16_t outputs[K_MOTOR_COUNT], uint32_t durationMs);
/* 연속 시험은 준비 중에도 주기적으로 갱신해야 한다. */
bool KMotor_Arm(void);
bool KMotor_Drive(uint16_t throttle, bool *running);
void KMotor_Update(void);
bool KMotor_Stop(void);
