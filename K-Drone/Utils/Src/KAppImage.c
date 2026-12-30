#include "KAppImage.h"

#include <stddef.h>
#include "KFlash.h"

/* 앱의 시작 주소부터 앱 정보까지의 거리. 앱이 어디에 저장돼 있어도 같다. */
#define K_APP_INFO_OFFSET (K_APP_INFO_ADDRESS - K_FLASH_APP_ADDRESS)

/* KDrone_FLASH.ld의 DTCMRAM 범위와 같아야 한다. */
#define K_STACK_START 0x20000000U
#define K_STACK_END   0x20020000U

/* Python zlib.crc32와 같은 CRC-32의 생성 다항식 (비트 순서를 뒤집은 형태) */
#define K_CRC32_POLYNOMIAL 0xEDB88320U
#define K_CRC32_INITIAL    0xFFFFFFFFU

/* 데이터를 이어서 계산할 수 있도록 중간값을 받고 돌려준다. */
static uint32_t KAppImage_UpdateCrc(uint32_t crc, const uint8_t *data, const uint32_t size)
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
static bool KAppImage_IsIntact(const uint32_t address)
{
    const uint8_t *const app = (const uint8_t *)address;
    const KAppInfo *const info = KAppImage_GetInfo(address);
    const uint32_t crcOffset = K_APP_INFO_OFFSET + offsetof(KAppInfo, crc);
    const uint32_t afterCrcOffset = crcOffset + sizeof(info->crc);

    /* 잘못된 크기를 믿으면 앱 영역 밖까지 읽으므로 CRC보다 먼저 확인한다. */
    if (info->size <= afterCrcOffset || info->size > K_FLASH_APP_SIZE)
    {
        return false;
    }

    /* 빌드할 때와 똑같이 CRC가 저장된 4바이트는 건너뛴다. (scripts/fill_app_info.py) */
    uint32_t crc = KAppImage_UpdateCrc(K_CRC32_INITIAL, app, crcOffset);
    crc = KAppImage_UpdateCrc(crc, app + afterCrcOffset, info->size - afterCrcOffset);
    return ~crc == info->crc;
}

/* TODO: CRC로는 누가 만든 앱인지 알 수 없다, 무선 업데이트를 넣거나 외부에 배포하기 전에 서명 검사를 추가한다. */
bool KAppImage_IsValid(const uint32_t address)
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

    return isStackOk && isEntryOk && isThumb && KAppImage_IsIntact(address);
}

const KAppInfo *KAppImage_GetInfo(const uint32_t address) { return (const KAppInfo *)(address + K_APP_INFO_OFFSET); }
