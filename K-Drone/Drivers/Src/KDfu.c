#include "KDfu.h"

#include "KDefine.h"
#include "main.h"

/* STM32H743에 내장된 ST 부트로더의 벡터 테이블 주소 (AN2606) */
#define K_DFU_BOOTLOADER_ADDRESS 0x1FF09800U
#define K_DFU_REQUEST_MAGIC      0xDF00B007U
/* 재부팅해도 값이 남는 SRAM4(RAM_D3)의 마지막 4바이트. 링커가 이 영역에 변수를 배치하지 않는다. */
#define K_DFU_REQUEST            (*(volatile uint32_t *)(D3_SRAM_BASE + 0xFFFCU))

void KDfu_Reboot(void)
{
    K_DFU_REQUEST = K_DFU_REQUEST_MAGIC;
    NVIC_SystemReset();
}

void KDfu_EnterIfRequested(void)
{
#if K_DEBUG
    if (K_DFU_REQUEST != K_DFU_REQUEST_MAGIC)
    {
        return;
    }
    /* 다음 부팅에서는 펌웨어가 정상 실행되도록 지운다. */
    K_DFU_REQUEST = 0U;
    __DSB();

    const uint32_t *const vectorTable = (const uint32_t *)K_DFU_BOOTLOADER_ADDRESS;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];
    SCB->VTOR = K_DFU_BOOTLOADER_ADDRESS;
    __DSB();
    __ISB();
    /* 스택을 바꾼 뒤에는 지역 변수를 쓸 수 없으므로 한 번에 처리한다. */
    __ASM volatile("msr msp, %0\n bx %1" : : "r"(stackPointer), "r"(entryPoint));
    __builtin_unreachable();
#endif
}
