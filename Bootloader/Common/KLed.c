#include "KLed.h"

#include "stm32h7xx.h"

/* BSRR의 상위 16비트에 쓰면 핀이 0이 된다. */
#define K_LED_BSRR_RESET_SHIFT 16U
/* MODER는 핀마다 2비트를 쓴다. */
#define K_LED_MODER_BITS       2U
#define K_LED_MODER_MASK       3U
#define K_LED_MODER_OUTPUT     1U

static void KLed_InitPin(KLedColor color)
{
    /* 0일 때 켜지므로, 출력으로 바꾸기 전에 1을 써야 순간적으로 켜지지 않는다. */
    KLed_Set(color, false);

    const uint32_t shift = (uint32_t)color * K_LED_MODER_BITS;
    GPIOE->MODER = (GPIOE->MODER & ~(K_LED_MODER_MASK << shift)) | (K_LED_MODER_OUTPUT << shift);
}

void KLed_Init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    /* 클럭이 실제로 켜진 뒤 GPIO에 접근하도록 되읽는다. */
    (void)RCC->AHB4ENR;

    KLed_InitPin(K_LED_GREEN);
    KLed_InitPin(K_LED_RED);
    KLed_InitPin(K_LED_BLUE);
}

void KLed_Set(KLedColor color, bool isOn)
{
    const uint32_t pinMask = 1UL << color;
    GPIOE->BSRR = isOn ? (pinMask << K_LED_BSRR_RESET_SHIFT) : pinMask;
}

void KLed_Toggle(KLedColor color)
{
    const bool isOn = (GPIOE->ODR & (1UL << color)) == 0U;
    KLed_Set(color, !isOn);
}
