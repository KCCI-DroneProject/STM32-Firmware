#include "KLed.h"

#include "stm32h7xx.h"

#define K_TICKS_PER_SECOND  1000U
#define K_GREEN_HOLD_MS     1000U
#define K_BLINK_INTERVAL_MS 500U

static volatile uint32_t tickMs;

/* 부트로더가 VTOR를 앱 주소로 바꿨을 때만 호출된다. 이름은 스타트업의 벡터 테이블에 정해져 있다. */
void SysTick_Handler(void) { tickMs++; }

static void KTestApp_Delay(uint32_t delayMs)
{
    const uint32_t startMs = tickMs;
    while ((tickMs - startMs) < delayMs)
    {
    }
}

int main(void)
{
    (void)SysTick_Config(SystemCoreClock / K_TICKS_PER_SECOND);

    /* 부트로더가 켠 초록 LED를 눈으로 볼 수 있도록 LED 초기화를 미룬다. */
    KTestApp_Delay(K_GREEN_HOLD_MS);
    KLed_Init();

    while (1)
    {
        KLed_Toggle(K_LED_BLUE);
        KTestApp_Delay(K_BLINK_INTERVAL_MS);
    }
}
