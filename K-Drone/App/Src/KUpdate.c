#include "KUpdate.h"

#include <string.h>
#include "KAppImage.h"
#include "KFlash.h"
#include "KFlight.h"
#include "KMotor.h"

#define K_UPDATE_ERASED_BYTE 0xFF

typedef struct
{
    bool isActive;
    uint32_t size;     /* 받기로 한 크기 */
    uint32_t received; /* 지금까지 받은 크기 */
    /* Flash는 32바이트씩만 쓸 수 있어 찰 때까지 모은다. */
    uint32_t block[K_FLASH_WRITE_WORDS];
} KUpdateState;

static KUpdateState state;

/* 모은 32바이트를 쓰고 비운다. 비운 자리는 지워진 값으로 두어 마지막 묶음의 남는 자리가 된다. */
static bool KUpdate_WriteBlock(const uint32_t offset)
{
    const bool isWritten = KFlash_Write(K_FLASH_STAGING_ADDRESS + offset, state.block);
    memset(state.block, K_UPDATE_ERASED_BYTE, sizeof(state.block));
    return isWritten;
}

static bool KUpdate_Append(const uint8_t *data, uint32_t length)
{
    while (length > 0U)
    {
        const uint32_t filled = state.received % K_FLASH_WRITE_SIZE;
        const uint32_t space = K_FLASH_WRITE_SIZE - filled;
        const uint32_t count = length < space ? length : space;
        memcpy((uint8_t *)state.block + filled, data, count);
        state.received += count;
        data += count;
        length -= count;

        const bool isFull = count == space;
        if (isFull && !KUpdate_WriteBlock(state.received - K_FLASH_WRITE_SIZE))
        {
            return false;
        }
    }
    return true;
}

/* 모두 받았으면 남은 데이터를 쓰고 앱 전체를 검사한다. */
static bool KUpdate_Verify(void)
{
    if (state.received != state.size)
    {
        return false;
    }

    const uint32_t remaining = state.size % K_FLASH_WRITE_SIZE;
    if (remaining != 0U && !KUpdate_WriteBlock(state.size - remaining))
    {
        return false;
    }
    /* 앱 뒤에 다른 데이터가 붙은 파일은 CRC가 맞을 수 있으므로 크기도 비교한다. */
    return KAppImage_IsValid(K_FLASH_STAGING_ADDRESS) &&
           KAppImage_GetInfo(K_FLASH_STAGING_ADDRESS)->size == state.size;
}

bool KUpdate_IsAllowed(void)
{
    if (KFlight_IsArmed())
    {
        return false;
    }
    /* 터미널의 motor 시험은 시동과 별개라 따로 확인한다. */
    for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
    {
        uint16_t speed;
        if (!KMotor_GetSpeed((KMotorId)i, &speed) || speed != 0U)
        {
            return false;
        }
    }
    return true;
}

bool KUpdate_Begin(const uint32_t size)
{
    state.isActive = false;
    if (size == 0U || size > K_FLASH_STAGING_SIZE)
    {
        return false;
    }

    for (uint32_t offset = 0; offset < size; offset += K_FLASH_SECTOR_SIZE)
    {
        if (!KFlash_EraseSector(K_FLASH_STAGING_ADDRESS + offset))
        {
            return false;
        }
    }

    state.size = size;
    state.received = 0;
    memset(state.block, K_UPDATE_ERASED_BYTE, sizeof(state.block));
    state.isActive = true;
    return true;
}

bool KUpdate_Write(const uint8_t *data, const uint32_t length)
{
    if (!state.isActive)
    {
        return false;
    }

    const bool isSizeOk = length <= state.size - state.received;
    if (!isSizeOk || !KUpdate_Append(data, length))
    {
        KUpdate_Cancel();
        return false;
    }
    return true;
}

bool KUpdate_Finish(void)
{
    if (!state.isActive)
    {
        return false;
    }

    if (!KUpdate_Verify())
    {
        KUpdate_Cancel();
        return false;
    }
    state.isActive = false;
    return true;
}

void KUpdate_Cancel(void)
{
    if (!state.isActive)
    {
        return;
    }

    state.isActive = false;
    /* 정상인 앱이 이미 다 써졌더라도, 취소했으면 부트로더가 설치하지 않게 첫 섹터를 지운다. */
    (void)KFlash_EraseSector(K_FLASH_STAGING_ADDRESS);
}
