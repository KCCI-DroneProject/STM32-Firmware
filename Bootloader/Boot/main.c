#include "KBoot.h"
#include "KLed.h"

int main(void)
{
    KLed_Init();

    if (KBoot_IsAppValid())
    {
        KLed_Set(K_LED_GREEN, true);
        KBoot_JumpToApp();
    }

    /* 실행할 앱이 없으면 빨간 LED를 켠 채로 머문다. */
    KLed_Set(K_LED_RED, true);
    while (1)
    {
    }
}
