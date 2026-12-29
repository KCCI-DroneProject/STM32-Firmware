#include "KBoot.h"
#include "KLed.h"

int main(void)
{
    KLed_Init();

    /* 복사하는 동안 파란 LED를 켜 둔다. 새 앱이 없으면 바로 꺼져 거의 보이지 않는다. */
    KLed_Set(K_LED_BLUE, true);
    KBoot_InstallUpdate();
    KLed_Set(K_LED_BLUE, false);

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
