#include "KBoot.h"

#include "KAppInfo.h"
#include "KFlash.h"
#include "stm32h7xx.h"

#include <stddef.h>
#include <string.h>

/* 앱의 시작 주소부터 앱 정보까지의 거리. 앱이 어디에 저장돼 있어도 같다. */
#define K_APP_INFO_OFFSET (K_APP_INFO_ADDRESS - K_FLASH_APP_ADDRESS)
#define K_ERASED_BYTE     0xFF

/* Linker/KTestApp_FLASH.ld의 DTCMRAM 범위와 같아야 한다. */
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

static const KAppInfo *KBoot_GetAppInfo(const uint32_t address)
{
    return (const KAppInfo *)(address + K_APP_INFO_OFFSET);
}

/* address에 저장된 앱 전체가 빌드했을 때와 같은지 확인한다. */
static bool KBoot_IsImageIntact(const uint32_t address)
{
    const uint8_t *const app = (const uint8_t *)address;
    const KAppInfo *const info = KBoot_GetAppInfo(address);
    const uint32_t crcOffset = K_APP_INFO_OFFSET + offsetof(KAppInfo, crc);
    const uint32_t afterCrcOffset = crcOffset + sizeof(info->crc);

    /* 잘못된 크기를 믿으면 앱 영역 밖까지 읽으므로 CRC보다 먼저 확인한다. */
    if (info->size <= afterCrcOffset || info->size > K_FLASH_APP_SIZE)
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

/* address에 저장된 앱이 정상인지 검사한다. */
static bool KBoot_IsImageValid(const uint32_t address)
{
    const uint32_t *const vectorTable = (const uint32_t *)address;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];

    /* 스택은 아래로 자라므로 초기값이 RAM의 끝 주소와 같아도 된다. */
    const bool isStackOk = (stackPointer > K_STACK_START) && (stackPointer <= K_STACK_END);
    /* 임시 저장 공간의 앱도 앱 자리에서 실행하도록 빌드됐으므로 범위는 address와 관계없이 앱 자리다. */
    const bool isEntryOk =
        (entryPoint >= K_FLASH_APP_ADDRESS) && (entryPoint < K_FLASH_APP_ADDRESS + K_FLASH_APP_SIZE);
    /* Cortex-M은 Thumb 명령만 실행하므로 함수 주소의 마지막 비트가 1이어야 한다. */
    const bool isThumb = (entryPoint & 1U) != 0U;

    return isStackOk && isEntryOk && isThumb && KBoot_IsImageIntact(address);
}

/* 임시 저장 공간의 앱을 앱 자리로 복사한다. size는 검사를 통과한 앱의 크기다. */
static bool KBoot_CopyUpdate(const uint32_t size)
{
    for (uint32_t offset = 0; offset < size; offset += K_FLASH_SECTOR_SIZE)
    {
        if (!KFlash_EraseSector(K_FLASH_APP_ADDRESS + offset))
        {
            return false;
        }
    }

    for (uint32_t offset = 0; offset < size; offset += K_FLASH_WRITE_SIZE)
    {
        const uint32_t remaining = size - offset;
        const uint32_t length = remaining < K_FLASH_WRITE_SIZE ? remaining : K_FLASH_WRITE_SIZE;
        /* 마지막 묶음이 32바이트보다 짧으면 남는 자리는 지워진 값으로 둔다. */
        uint32_t data[K_FLASH_WRITE_WORDS];
        memset(data, K_ERASED_BYTE, sizeof(data));
        memcpy(data, (const void *)(K_FLASH_STAGING_ADDRESS + offset), length);
        if (!KFlash_Write(K_FLASH_APP_ADDRESS + offset, data))
        {
            return false;
        }
    }
    return true;
}

void KBoot_InstallUpdate(void)
{
    /* 새 앱이 정상일 때만 기존 앱을 지운다. */
    if (!KBoot_IsImageValid(K_FLASH_STAGING_ADDRESS))
    {
        return;
    }

    /* 복사가 잘못됐을 때 다시 시도할 수 있도록, 복사한 앱을 확인하기 전에는 새 앱을 지우지 않는다. */
    if (!KBoot_CopyUpdate(KBoot_GetAppInfo(K_FLASH_STAGING_ADDRESS)->size) || !KBoot_IsAppValid())
    {
        return;
    }

    /* 첫 섹터만 지워도 검사를 통과하지 못하므로 다음 부팅 때 다시 복사하지 않는다. */
    (void)KFlash_EraseSector(K_FLASH_STAGING_ADDRESS);
}

bool KBoot_IsAppValid(void) { return KBoot_IsImageValid(K_FLASH_APP_ADDRESS); }

void KBoot_JumpToApp(void)
{
    const uint32_t *const vectorTable = (const uint32_t *)K_FLASH_APP_ADDRESS;
    const uint32_t stackPointer = vectorTable[0];
    const uint32_t entryPoint = vectorTable[1];

    /* 인터럽트와 PLL은 켜지 않고 캐시는 CRC 계산 뒤에 껐으므로, 여기서 따로 끌 것이 없다. */
    SCB->VTOR = K_FLASH_APP_ADDRESS;
    __DSB();
    __ISB();

    /* MSP를 바꾸면 스택의 지역변수를 읽을 수 없으므로, 두 값을 레지스터에 올린 뒤 이어서 점프한다. */
    __ASM volatile("msr msp, %0\n"
                   "bx %1" : : "r"(stackPointer),
                   "r"(entryPoint));
    __builtin_unreachable();
}
