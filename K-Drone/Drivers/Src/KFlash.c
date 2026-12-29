#include "KFlash.h"

#include "stm32h7xx.h"

/* RM0433 4.5.1의 잠금 해제 키 */
#define K_FLASH_KEY1 0x45670123U
#define K_FLASH_KEY2 0xCDEF89ABU

#define K_FLASH_ERRORS (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR | FLASH_SR_OPERR)
/* 한 번에 32비트씩 처리한다. HAL의 FLASH_VOLTAGE_RANGE_3과 같은 값이다. */
#define K_FLASH_PSIZE  FLASH_CR_PSIZE_1

/* 섹터 지우기는 최대 약 2초 걸린다. CYCCNT는 32비트라 480MHz에서 약 8.9초까지만 잴 수 있다. */
#define K_FLASH_TIMEOUT_S 4U
/* Cortex-M7에서 DWT 레지스터의 쓰기 잠금을 푸는 키 */
#define K_DWT_UNLOCK_KEY  0xC5ACCE55U

/* 부트로더나 실행 중인 앱을 지우지 않도록 임시 저장 공간 안의 정렬된 주소만 허용한다. */
static bool KFlash_IsAddressOk(const uint32_t address, const uint32_t alignment)
{
    const bool isInStaging =
        (address >= K_FLASH_STAGING_ADDRESS) && (address < K_FLASH_STAGING_ADDRESS + K_FLASH_STAGING_SIZE);
    return isInStaging && (address % alignment) == 0U;
}

/* 부트로더에서는 HAL_GetTick()이 늘지 않으므로 CPU 클럭을 세는 카운터로 시간을 잰다. */
static bool KFlash_WaitIdle(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = K_DWT_UNLOCK_KEY;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const uint32_t startCycle = DWT->CYCCNT;
    while ((FLASH->SR2 & FLASH_SR_QW) != 0U)
    {
        if ((DWT->CYCCNT - startCycle) > K_FLASH_TIMEOUT_S * SystemCoreClock)
        {
            return false;
        }
    }
    return true;
}

static bool KFlash_Begin(void)
{
    /* 지난번에 타임아웃된 작업이 아직 진행 중이면 설정을 바꾸지 않는다. */
    if (!KFlash_WaitIdle())
    {
        return false;
    }

    /* 풀린 상태에서 키를 다시 쓰면 리셋할 때까지 잠기므로 잠겼을 때만 쓴다. */
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0U)
    {
        FLASH->KEYR2 = K_FLASH_KEY1;
        FLASH->KEYR2 = K_FLASH_KEY2;
    }
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0U)
    {
        return false;
    }

    /* 이전 오류가 남아 있으면 새 작업이 거부될 수 있다. */
    FLASH->CCR2 = K_FLASH_ERRORS;
    FLASH->CR2 = (FLASH->CR2 & ~FLASH_CR_PSIZE) | K_FLASH_PSIZE;
    return true;
}

static bool KFlash_End(void)
{
    const bool isIdle = KFlash_WaitIdle();
    const bool hasError = (FLASH->SR2 & K_FLASH_ERRORS) != 0U;

    FLASH->CR2 &= ~(FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_PG);
    FLASH->CR2 |= FLASH_CR_LOCK;
    return isIdle && !hasError;
}

bool KFlash_EraseSector(const uint32_t address)
{
    if (!KFlash_IsAddressOk(address, K_FLASH_SECTOR_SIZE) || !KFlash_Begin())
    {
        return false;
    }

    /* 섹터 번호는 뱅크마다 0부터 센다. 임시 저장 공간은 뱅크 2의 0번에서 시작한다. */
    const uint32_t sector = (address - K_FLASH_STAGING_ADDRESS) / K_FLASH_SECTOR_SIZE;
    FLASH->CR2 = (FLASH->CR2 & ~FLASH_CR_SNB) | (sector << FLASH_CR_SNB_Pos) | FLASH_CR_SER;
    FLASH->CR2 |= FLASH_CR_START;
    return KFlash_End();
}

bool KFlash_Write(const uint32_t address, const uint32_t data[K_FLASH_WRITE_WORDS])
{
    if (!KFlash_IsAddressOk(address, K_FLASH_WRITE_SIZE) || !KFlash_Begin())
    {
        return false;
    }

    volatile uint32_t *const target = (volatile uint32_t *)address;
    FLASH->CR2 |= FLASH_CR_PG;
    /* PG가 설정된 뒤에 데이터가 도착하고, 데이터가 모두 도착한 뒤에 완료를 확인하게 한다. */
    __DSB();
    for (uint32_t i = 0; i < K_FLASH_WRITE_WORDS; ++i)
    {
        target[i] = data[i];
    }
    __DSB();
    return KFlash_End();
}
