#pragma once

/* 보드 윗면의 RGB LED. 앱과 부트로더가 함께 쓰므로 HAL과 FreeRTOS에 의존하지 않는다. */

/* 빨강, 초록, 파랑의 값은 GPIOE의 핀 비트다. (Docs/MicoAir743v2Pinout.md) */
typedef enum
{
    K_LED_OFF = 0,
    K_LED_GREEN = 1 << 2,
    K_LED_RED = 1 << 3,
    K_LED_BLUE = 1 << 4,
    K_LED_YELLOW = K_LED_RED | K_LED_GREEN,
    K_LED_MAGENTA = K_LED_RED | K_LED_BLUE,
    K_LED_CYAN = K_LED_GREEN | K_LED_BLUE,
    K_LED_WHITE = K_LED_RED | K_LED_GREEN | K_LED_BLUE,
} KLedColor;

/* LED 핀을 출력으로 설정하고 LED를 끈다. 앱은 MX_GPIO_Init()이 같은 설정을 하므로 부르지 않아도 된다. */
void KLed_Init(void);
/* 이전 색을 지우고 color로 바꾼다. 레지스터에 한 번만 쓰므로 여러 태스크와 ISR에서 불러도 된다. */
void KLed_SetColor(KLedColor color);
