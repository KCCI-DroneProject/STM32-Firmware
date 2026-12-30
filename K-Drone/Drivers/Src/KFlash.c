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

/* 두 뱅크는 같은 레지스터를 따로 가지고 있어 동시에 다른 작업을 할 수 있다. */
typedef struct
{
    uint32_t address; /* 뱅크의 시작 주소 */
    volatile uint32_t *key;
    volatile uint32_t *control;
    volatile uint32_t *status;
    volatile uint32_t *clear;
} KFlashBank;

static const KFlashBank BANK1 = {FLASH_BANK1_BASE, &FLASH->KEYR1, &FLASH->CR1, &FLASH->SR1, &FLASH->CCR1};
static const KFlashBank BANK2 = {FLASH_BANK2_BASE, &FLASH->KEYR2, &FLASH->CR2, &FLASH->SR2, &FLASH->CCR2};

static const KFlashBank *KFlash_GetBank(const uint32_t address)
{
    return address < FLASH_BANK2_BASE ? &BANK1 : &BANK2;
}

/* 부트로더나 실행 중인 앱을 지우지 않도록 허용한 공간 안의 정렬된 주소인지 확인한다. */
static bool KFlash_IsAddressOk(const uint32_t address, const uint32_t alignment)
{
    bool isAllowed =
        (address >= K_FLASH_STAGING_ADDRESS) && (address < K_FLASH_STAGING_ADDRESS + K_FLASH_STAGING_SIZE);
#ifdef K_FLASH_ALLOW_APP
    isAllowed =
        isAllowed || ((address >= K_FLASH_APP_ADDRESS) && (address < K_FLASH_APP_ADDRESS + K_FLASH_APP_SIZE));
#endif
    return isAllowed && (address % alignment) == 0U;
}

/* 부트로더에서는 HAL_GetTick()이 늘지 않으므로 CPU 클럭을 세는 카운터로 시간을 잰다. */
static bool KFlash_WaitIdle(const KFlashBank *const bank)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = K_DWT_UNLOCK_KEY;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const uint32_t startCycle = DWT->CYCCNT;
    while ((*bank->status & FLASH_SR_QW) != 0U)
    {
        if ((DWT->CYCCNT - startCycle) > K_FLASH_TIMEOUT_S * SystemCoreClock)
        {
            return false;
        }
    }
    return true;
}

static bool KFlash_Begin(const KFlashBank *const bank)
{
    /* 지난번에 타임아웃된 작업이 아직 진행 중이면 설정을 바꾸지 않는다. */
    if (!KFlash_WaitIdle(bank))
    {
        return false;
    }

    /* 풀린 상태에서 키를 다시 쓰면 리셋할 때까지 잠기므로 잠겼을 때만 쓴다. */
    if ((*bank->control & FLASH_CR_LOCK) != 0U)
    {
        *bank->key = K_FLASH_KEY1;
        *bank->key = K_FLASH_KEY2;
    }
    if ((*bank->control & FLASH_CR_LOCK) != 0U)
    {
        return false;
    }

    /* 이전 오류가 남아 있으면 새 작업이 거부될 수 있다. */
    *bank->clear = K_FLASH_ERRORS;
    *bank->control = (*bank->control & ~FLASH_CR_PSIZE) | K_FLASH_PSIZE;
    return true;
}

static bool KFlash_End(const KFlashBank *const bank)
{
    const bool isIdle = KFlash_WaitIdle(bank);
    const bool hasError = (*bank->status & K_FLASH_ERRORS) != 0U;

    *bank->control &= ~(FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_PG);
    *bank->control |= FLASH_CR_LOCK;
    return isIdle && !hasError;
}

bool KFlash_EraseSector(const uint32_t address)
{
    const KFlashBank *const bank = KFlash_GetBank(address);
    if (!KFlash_IsAddressOk(address, K_FLASH_SECTOR_SIZE) || !KFlash_Begin(bank))
    {
        return false;
    }

    /* 섹터 번호는 뱅크마다 0부터 센다. 앱은 뱅크 1의 2번, 임시 저장 공간은 뱅크 2의 0번에서 시작한다. */
    const uint32_t sector = (address - bank->address) / K_FLASH_SECTOR_SIZE;
    *bank->control = (*bank->control & ~FLASH_CR_SNB) | (sector << FLASH_CR_SNB_Pos) | FLASH_CR_SER;
    *bank->control |= FLASH_CR_START;
    return KFlash_End(bank);
}

bool KFlash_Write(const uint32_t address, const uint32_t data[K_FLASH_WRITE_WORDS])
{
    const KFlashBank *const bank = KFlash_GetBank(address);
    if (!KFlash_IsAddressOk(address, K_FLASH_WRITE_SIZE) || !KFlash_Begin(bank))
    {
        return false;
    }

    volatile uint32_t *const target = (volatile uint32_t *)address;
    *bank->control |= FLASH_CR_PG;
    /* PG가 설정된 뒤에 데이터가 도착하고, 데이터가 모두 도착한 뒤에 완료를 확인하게 한다. */
    __DSB();
    for (uint32_t i = 0; i < K_FLASH_WRITE_WORDS; ++i)
    {
        target[i] = data[i];
    }
    __DSB();
    return KFlash_End(bank);
}
