#include "KBoot.h"

#include "KAppInfo.h"
#include "stm32h7xx.h"

#include <stddef.h>

/* Linker/KTestApp_FLASH.ld의 FLASH, DTCMRAM 범위와 같아야 한다. */
#define K_APP_ADDRESS 0x08040000U
#define K_APP_SIZE    (768U * 1024U)
#define K_STACK_START 0x20000000U
#define K_STACK_END   0x20020000U

/* Python zlib.crc32와 같은 CRC-32의 생성 다항식 (비트 순서를 뒤집은 형태) */
#define K_CRC32_POLYNOMIAL 0xEDB88320U
#define K_CRC32_INITIAL    0xFFFFFFFFU

/* 데이터를 이어서 계산할 수 있도록 중간값을 받고 돌려준다. */
static uint32_t KBoot_UpdateCrc(uint32_t crc, const uint8_t *data, const uint32_t size)
{
    for (uint32_t i = 0; i < size; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8U; ++bit)
        {
            const bool isLowBitSet = (crc & 1U) != 0U;
            crc >>= 1;
            if (isLowBitSet)
            {
                crc ^= K_CRC32_POLYNOMIAL;
            }
        }
    }
    return crc;
}

/* 앱 전체가 빌드했을 때와 같은지 확인한다. */
static bool KBoot_IsAppIntact(void)
{
    const uint8_t *const app = (const uint8_t *)K_APP_ADDRESS;
    const KAppInfo *const info = (const KAppInfo *)K_APP_INFO_ADDRESS;
    const uint32_t crcOffset = K_APP_INFO_ADDRESS + offsetof(KAppInfo, crc) - K_APP_ADDRESS;
    const uint32_t afterCrcOffset = crcOffset + sizeof(info->crc);

    /* 잘못된 크기를 믿으면 앱 영역 밖까지 읽으므로 CRC보다 먼저 확인한다. */
    if (info->size <= afterCrcOffset || info->size > K_APP_SIZE)
    {
        return false;
    }

    /* 같은 코드를 수십만 번 반복하므로 느린 Flash 대신 캐시에서 실행한다. */
    SCB_EnableICache();
    /* 빌드할 때와 똑같이 CRC가 저장된 4바이트는 건너뛴다. (scripts/fill_app_info.py) */
    uint32_t crc = KBoot_UpdateCrc(K_CRC32_INITIAL, app, crcOffset);
    crc = KBoot_UpdateCrc(crc, app + afterCrcOffset, info->size - afterCrcOffset);
    /* 앱은 리셋 직후처럼 캐시가 꺼진 상태에서 시작해야 한다. */
    SCB_DisableICache();
    return ~crc == info->crc;
}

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

    return isStackOk && isEntryOk && isThumb && KBoot_IsAppIntact();
}

void KBoot_JumpToApp(void)
{
    const uint32_t *const vectorTable = (const uint32_t *)K_APP_ADDRESS;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];

    /* 인터럽트와 PLL은 켜지 않고 캐시는 CRC 계산 뒤에 껐으므로, 여기서 따로 끌 것이 없다. */
    SCB->VTOR = K_APP_ADDRESS;
    __DSB();
    __ISB();

    /* MSP를 바꾸면 스택의 지역변수를 읽을 수 없으므로, 두 값을 레지스터에 올린 뒤 이어서 점프한다. */
    __ASM volatile("msr msp, %0\n"
                   "bx %1" : : "r"(stackPointer),
                   "r"(entryPoint));
    __builtin_unreachable();
}
