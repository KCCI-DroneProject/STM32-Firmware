#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 앱 태스크에서 M1~M4 중 하나를 테스트한 뒤 해당 출력을 끈다. */
bool KMotor_Test(uint8_t motorNumber);

/* 앱 태스크에서 M1~M4에 동시에 테스트 PWM을 보낸 뒤 출력을 끈다. */
bool KMotor_TestAll(void);
