#include "KBoot.h"
#include "KLed.h"
#include "stm32h7xx.h"

int main(void)
{
    KLed_Init();

    /* 앱 검사와 복사가 끝날 때까지 켜 둔다. 주황은 밝기 조절(PWM)이 필요해 가장 가까운 노랑을 쓴다. */
    KLed_SetColor(K_LED_YELLOW);
    KBoot_InstallUpdate();

    if (KBoot_IsAppValid())
    {
        KLed_SetColor(K_LED_GREEN);
        KBoot_JumpToApp();
    }

    /* 실행할 앱이 없으면 빨간 LED를 켠 채로 CPU를 재운다. 자는 동안에도 LED는 켜져 있다. */
    KLed_SetColor(K_LED_RED);
    while (1)
    {
        __WFI();
    }
}
