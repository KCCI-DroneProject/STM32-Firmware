#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 태스크에서 M1~M4 중 하나에 테스트 PWM을 보낸 뒤 해당 출력을 끈다. */
bool KMotor_Test(uint8_t motorNumber);
