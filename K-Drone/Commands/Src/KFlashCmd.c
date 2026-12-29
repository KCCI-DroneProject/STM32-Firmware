#include "KCmd.h"

#include "KFlash.h"
#include "KFlight.h"
#include "KMotor.h"
#include "main.h"

#define K_FLASH_CMD_ERASED       0xFFFFFFFFU
#define K_FLASH_CMD_TEST_END     (K_FLASH_STAGING_ADDRESS + K_FLASH_SECTOR_SIZE)
#define K_FLASH_CMD_BOOT_ADDRESS 0x08000000U
#define K_FLASH_CMD_APP_ADDRESS  0x08040000U

/* 시험하는 동안 CLI가 멈춰 정지 명령을 받을 수 없으므로 모터를 쓰는 중이면 거부한다. */
static bool KFlashCmd_IsMotorInUse(void)
{
    if (KFlight_IsArmed())
    {
        return true;
    }
    for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
    {
        uint16_t speed;
        if (!KMotor_GetSpeed((KMotorId)i, &speed) || speed != 0U)
        {
            return true;
        }
    }
    return false;
}

/* 부트로더와 앱의 주소는 거부해야 한다. */
static bool KFlashCmd_TestGuard(void)
{
    const uint32_t data[K_FLASH_WRITE_WORDS] = {0};
    const bool eraseAccepted =
        KFlash_EraseSector(K_FLASH_CMD_BOOT_ADDRESS) || KFlash_EraseSector(K_FLASH_CMD_APP_ADDRESS);
    const bool writeAccepted =
        KFlash_Write(K_FLASH_CMD_BOOT_ADDRESS, data) || KFlash_Write(K_FLASH_CMD_APP_ADDRESS, data);
    return !eraseAccepted && !writeAccepted;
}

/* 첫 섹터의 각 워드에 자기 주소를 쓴다. 엉뚱한 자리에 쓰이면 읽을 때 드러난다. */
static bool KFlashCmd_WritePattern(void)
{
    for (uint32_t address = K_FLASH_STAGING_ADDRESS; address < K_FLASH_CMD_TEST_END; address += K_FLASH_WRITE_SIZE)
    {
        uint32_t data[K_FLASH_WRITE_WORDS];
        for (uint32_t i = 0; i < K_FLASH_WRITE_WORDS; ++i)
        {
            data[i] = address + i * sizeof(uint32_t);
        }
        if (!KFlash_Write(address, data))
        {
            KCmd_Printf("flash: write error at 0x%08lX\r\n", (unsigned long)address);
            return false;
        }
    }
    return true;
}

/* 첫 섹터 전체를 읽어 비교한다. isErased면 지워진 값, 아니면 WritePattern이 쓴 값이어야 한다. */
static bool KFlashCmd_Verify(const bool isErased)
{
    for (uint32_t address = K_FLASH_STAGING_ADDRESS; address < K_FLASH_CMD_TEST_END; address += sizeof(uint32_t))
    {
        const uint32_t expected = isErased ? K_FLASH_CMD_ERASED : address;
        const uint32_t actual = *(const volatile uint32_t *)address;
        if (actual != expected)
        {
            KCmd_Printf("flash: mismatch at 0x%08lX: 0x%08lX, expected 0x%08lX\r\n", (unsigned long)address,
                        (unsigned long)actual, (unsigned long)expected);
            return false;
        }
    }
    return true;
}

static bool KFlashCmd_RunTest(void)
{
    const bool isGuarded = KFlashCmd_TestGuard();
    KCmd_Printf("flash: guard %s\r\n", isGuarded ? "ok" : "FAIL");
    if (!isGuarded)
    {
        return false;
    }

    const uint32_t eraseStart = HAL_GetTick();
    const bool isErased = KFlash_EraseSector(K_FLASH_STAGING_ADDRESS);
    const uint32_t eraseMs = HAL_GetTick() - eraseStart;
    KCmd_Printf("flash: erase %s, %lu ms\r\n", isErased ? "ok" : "FAIL", (unsigned long)eraseMs);
    if (!isErased || !KFlashCmd_Verify(true))
    {
        return false;
    }

    const uint32_t writeStart = HAL_GetTick();
    const bool isWritten = KFlashCmd_WritePattern();
    const uint32_t writeMs = HAL_GetTick() - writeStart;
    KCmd_Printf("flash: write %s, %lu ms\r\n", isWritten ? "ok" : "FAIL", (unsigned long)writeMs);
    return isWritten && KFlashCmd_Verify(false);
}

K_COMMAND_GROUP(flash, "internal flash staging area test")

/* 쓴 값은 재부팅 뒤에도 확인할 수 있도록 지우지 않고 남겨 둔다. */
K_COMMAND(flash, test, "", "erase, write and verify first staging sector (0x08100000, 128 KB)")
{
    if (args[0] != '\0')
    {
        return false;
    }
    if (KFlashCmd_IsMotorInUse())
    {
        KCmd_Printf("flash: rejected (motor in use)\r\n");
        return true;
    }

    /* 지우고 쓰는 동안 비행 태스크가 1ms 주기를 지켰는지 함께 확인한다. */
    KFlightState before;
    KFlightState after;
    KFlight_GetState(&before);
    const bool isPassed = KFlashCmd_RunTest();
    KFlight_GetState(&after);
    KCmd_Printf("flash: test %s, flight late +%lu, imu fail +%lu\r\n", isPassed ? "PASS" : "FAIL",
                (unsigned long)(after.lateCount - before.lateCount),
                (unsigned long)(after.failCount - before.failCount));
    return true;
}
