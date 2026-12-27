#include "KBoot.h"

#include "stm32h7xx.h"

/* Linker/KTestApp_FLASH.ld의 FLASH, DTCMRAM 범위와 같아야 한다. */
#define K_APP_ADDRESS 0x08040000U
#define K_APP_SIZE    (768U * 1024U)
#define K_STACK_START 0x20000000U
#define K_STACK_END   0x20020000U

bool KBoot_IsAppValid(void)
{
    const uint32_t *const vectorTable = (const uint32_t *)K_APP_ADDRESS;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];

    /* 스택은 아래로 자라므로 초기값이 RAM의 끝 주소와 같아도 된다. */
    const bool isStackOk = (stackPointer > K_STACK_START) && (stackPointer <= K_STACK_END);
    const bool isEntryOk = (entryPoint >= K_APP_ADDRESS) && (entryPoint < K_APP_ADDRESS + K_APP_SIZE);
    /* Cortex-M은 Thumb 명령만 실행하므로 함수 주소의 마지막 비트가 1이어야 한다. */
    const bool isThumb = (entryPoint & 1U) != 0U;

    return isStackOk && isEntryOk && isThumb;
}

void KBoot_JumpToApp(void)
{
    const uint32_t *const vectorTable = (const uint32_t *)K_APP_ADDRESS;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];

    /* 부트로더는 인터럽트, PLL, 캐시를 켜지 않으므로 따로 끌 것이 없다. */
    SCB->VTOR = K_APP_ADDRESS;
    __DSB();
    __ISB();

    /* MSP를 바꾸면 스택의 지역변수를 읽을 수 없으므로, 두 값을 레지스터에 올린 뒤 이어서 점프한다. */
    __ASM volatile("msr msp, %0\n"
                   "bx %1" : : "r"(stackPointer),
                   "r"(entryPoint));
    __builtin_unreachable();
}
