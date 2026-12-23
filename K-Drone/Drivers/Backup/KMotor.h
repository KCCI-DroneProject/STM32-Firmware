#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 앱 태스크에서 선택한 모터만 테스트한다. 나머지에는 DShot 정지를 보낸다. */
bool KMotor_Test(uint8_t motorNumber);

/* 앱 태스크에서 M1~M4에 동시에 DShot300 테스트 신호를 보낸 뒤 출력을 끈다. */
bool KMotor_TestAll(void);
