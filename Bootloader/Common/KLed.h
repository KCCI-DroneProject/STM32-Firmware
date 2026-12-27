#pragma once

#include <stdbool.h>

/* 값은 GPIOE의 핀 번호다. (docs/MicoAir743v2Pinout.md) */
typedef enum
{
    K_LED_GREEN = 2,
    K_LED_RED = 3,
    K_LED_BLUE = 4,
} KLedColor;

/* LED 핀을 출력으로 설정한다. 세 LED 모두 꺼진 상태로 시작한다. */
void KLed_Init(void);
void KLed_Set(KLedColor color, bool isOn);
void KLed_Toggle(KLedColor color);
