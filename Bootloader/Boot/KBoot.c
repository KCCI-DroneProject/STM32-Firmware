#include "KBoot.h"

#include "KAppImage.h"
#include "KFlash.h"
#include "stm32h7xx.h"

#include <string.h>

#define K_ERASED_BYTE 0xFF

/* 마지막 앱 검사에서 고칠 수 없는 Flash 읽기 오류(이중 ECC 오류)가 있었는지 확인한다. */
static bool KBoot_HasReadError(void) { return ((FLASH->SR1 | FLASH->SR2) & FLASH_SR_DBECCERR) != 0U; }

/* address에 저장된 앱이 정상인지 검사한다. */
static bool KBoot_IsImageValid(const uint32_t address)
{
    FLASH->CCR1 = FLASH_CCR_CLR_DBECCERR;
    FLASH->CCR2 = FLASH_CCR_CLR_DBECCERR;

    /* 지우거나 쓰는 중에 전원이 꺼진 자리를 읽으면 버스 오류가 난다. 그대로 두면 켤 때마다 여기서 멈추므로,
       검사하는 동안은 무시하고 끝난 뒤 KBoot_HasReadError()로 확인한다. BFHFNMIGN은 FAULTMASK와 함께 켜야 동작한다. */
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    __set_FAULTMASK(1);
    __DSB();
    __ISB();

    /* CRC 계산은 같은 코드를 수십만 번 반복하므로 느린 Flash 대신 캐시에서 실행한다. */
    SCB_EnableICache();
    const bool isValid = KAppImage_IsValid(address);
    /* 앱은 리셋 직후처럼 캐시가 꺼진 상태에서 시작해야 한다. */
    SCB_DisableICache();

    __DSB();
    __set_FAULTMASK(0);
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();

    /* 읽기 오류가 있었으면 읽은 값을 믿을 수 없으므로 CRC가 맞아도 거부한다. */
    return isValid && !KBoot_HasReadError();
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

/* TODO: 설치한 앱이 실행 중 멈춰도 이전 앱으로 되돌리지 못한다, DFU나 SWD 없이 업데이트하기 전에 추가한다. */
void KBoot_InstallUpdate(void)
{
    /* 새 앱이 정상일 때만 기존 앱을 지운다. */
    if (!KBoot_IsImageValid(K_FLASH_STAGING_ADDRESS))
    {
        /* 앱도 이 공간을 읽으므로 오류를 남기지 않는다. 첫 섹터가 비면 검사가 바로 끝나 뒤 섹터는 읽지 않고,
           뒤 섹터는 다음 업데이트를 시작할 때 지운다. */
        if (KBoot_HasReadError())
        {
            (void)KFlash_EraseSector(K_FLASH_STAGING_ADDRESS);
        }
        return;
    }

    /* 복사가 잘못됐을 때 다시 시도할 수 있도록, 복사한 앱을 확인하기 전에는 새 앱을 지우지 않는다. */
    if (!KBoot_CopyUpdate(KAppImage_GetInfo(K_FLASH_STAGING_ADDRESS)->size) || !KBoot_IsAppValid())
    {
        /* 재부팅하면 남아 있는 새 앱을 처음부터 다시 검사하고 복사한다.
           TODO: 횟수를 제한하지 않는다, Flash 고장으로 재부팅이 반복되면 제한을 추가한다. */
        NVIC_SystemReset();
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
