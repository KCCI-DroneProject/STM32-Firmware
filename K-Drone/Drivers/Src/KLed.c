#include "KLed.h"

#include "stm32h7xx.h"

/* BSRR의 상위 16비트에 쓰면 핀이 0이 된다. */
#define K_LED_BSRR_RESET_SHIFT 16U

void KLed_Init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    /* 클럭이 실제로 켜진 뒤 GPIO에 접근하도록 되읽는다. */
    (void)RCC->AHB4ENR;

    /* 0일 때 켜지므로, 출력으로 바꾸기 전에 1을 써야 순간적으로 켜지지 않는다. */
    KLed_SetColor(K_LED_OFF);

    const uint32_t modeMask = GPIO_MODER_MODE2 | GPIO_MODER_MODE3 | GPIO_MODER_MODE4;
    const uint32_t outputMode = GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0 | GPIO_MODER_MODE4_0;
    GPIOE->MODER = (GPIOE->MODER & ~modeMask) | outputMode;
}

void KLed_SetColor(const KLedColor color)
{
    /* LED가 아닌 핀은 건드리지 않는다. */
    const uint32_t onPins = (uint32_t)color & K_LED_WHITE;
    const uint32_t offPins = K_LED_WHITE & ~onPins;
    GPIOE->BSRR = (onPins << K_LED_BSRR_RESET_SHIFT) | offPins;
}
