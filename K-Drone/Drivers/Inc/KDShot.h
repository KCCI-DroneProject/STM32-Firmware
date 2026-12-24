#pragma once

#include "KMotor.h"

bool KDShot_Init(void);
bool KDShot_Enable(void);
void KDShot_Disable(void);
/* 검증된 M1~M4 출력값으로 프레임을 준비한 뒤 같은 프레임을 반복 전송할 수 있다. */
void KDShot_BuildFrame(const uint16_t outputs[K_MOTOR_COUNT]);
bool KDShot_SendFrame(void);
bool KDShot_DeInit(void);
