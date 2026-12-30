#include "KCmd.h"

#include "KApp.h"
#include "KAppImage.h"
#include "KDefine.h"
#include "KFlash.h"
#include "KLogger.h"
#include "KUpdate.h"
#include "KUsb.h"
#include "cmsis_os2.h"
#include "main.h"

/* PC는 이만큼 보내고 응답을 기다린다. USB 수신 큐보다 크면 넘친 데이터가 사라진다. */
#define K_UPDATE_CMD_CHUNK_SIZE K_USB_RX_QUEUE_SIZE
#define K_UPDATE_CMD_TIMEOUT_MS 2000U

/* length만큼 모두 받으면 true. 데이터가 오지 않거나 USB가 끊기면 false를 반환한다. */
static bool KUpdateCmd_Receive(uint8_t *data, const uint32_t length)
{
    uint32_t received = 0;
    uint32_t lastTick = HAL_GetTick();
    while (received < length)
    {
        if (KUsb_Read(&data[received]))
        {
            ++received;
            lastTick = HAL_GetTick();
            continue;
        }
        if (!KUsb_IsOpen() || HAL_GetTick() - lastTick >= K_UPDATE_CMD_TIMEOUT_MS)
        {
            return false;
        }
        osDelay(1);
    }
    return true;
}

/* 한 묶음을 Flash에 다 쓴 뒤에 응답하므로, PC가 다음 묶음을 보낼 때는 수신 큐가 비어 있다. */
static bool KUpdateCmd_ReceiveApp(const uint32_t size)
{
    uint8_t chunk[K_UPDATE_CMD_CHUNK_SIZE];
    uint32_t received = 0;
    while (received < size)
    {
        const uint32_t remaining = size - received;
        const uint32_t length = remaining < sizeof(chunk) ? remaining : sizeof(chunk);
        if (!KUpdateCmd_Receive(chunk, length))
        {
            KUpdate_Cancel();
            KCmd_Printf("update: fail (no data)\r\n");
            return false;
        }
        if (!KUpdate_Write(chunk, length))
        {
            KCmd_Printf("update: fail (flash write)\r\n");
            return false;
        }
        received += length;
        KCmd_Printf("update: ok %lu\r\n", (unsigned long)received);
    }
    return true;
}

K_COMMAND_GROUP(update, "receive and install new app")

/* 응답 형식은 scripts/update_app.py와 같아야 한다. 끝날 때까지 이 함수가 USB를 직접 읽으므로
   받은 데이터가 명령으로 처리되지 않는다. 그동안 다른 명령도 받을 수 없다. */
K_RELEASE_COMMAND(update, start, "<size>", "receive .bin, used by scripts/update_app.py")
{
    int32_t size;
    if (!KCmd_NextInt(&args, 1, K_FLASH_STAGING_SIZE, &size) || args[strspn(args, " ")] != '\0')
    {
        return false;
    }
    if (!KUpdate_IsAllowed())
    {
        KCmd_Printf("update: fail (motor in use)\r\n");
        return true;
    }
    if (!KUpdate_Begin((uint32_t)size))
    {
        KCmd_Printf("update: fail (flash erase)\r\n");
        return true;
    }

    /* 명령 뒤에 남은 줄바꿈 등이 앱 파일에 섞이지 않게 버린다. */
    uint8_t unused;
    while (KUsb_Read(&unused))
    {
    }
    KCmd_Printf("update: ready %u\r\n", K_UPDATE_CMD_CHUNK_SIZE);
    if (!KUpdateCmd_ReceiveApp((uint32_t)size))
    {
        return true;
    }

    if (!KUpdate_Finish())
    {
        KCmd_Printf("update: fail (invalid app)\r\n");
        return true;
    }
    KCmd_Printf("update: done %.*s\r\n", (int)K_APP_INFO_VERSION_SIZE,
                KAppImage_GetInfo(K_FLASH_STAGING_ADDRESS)->version);
    return true;
}

/* 받기와 재시작을 나눠, 미리 받아 두고 원하는 때에 설치할 수 있게 한다. 설치는 재시작한 뒤 부트로더가 한다. */
K_RELEASE_COMMAND(update, install, "", "reboot and install received app")
{
    if (!KUpdate_IsAllowed())
    {
        KCmd_Printf("update: fail (motor in use)\r\n");
        return true;
    }
    if (!KAppImage_IsValid(K_FLASH_STAGING_ADDRESS))
    {
        KCmd_Printf("update: fail (no new app)\r\n");
        return true;
    }

    KCmd_Printf("update: installing %.*s\r\n", (int)K_APP_INFO_VERSION_SIZE,
                KAppImage_GetInfo(K_FLASH_STAGING_ADDRESS)->version);
    KApp_DeInit();
    KLogger_Update();
    osDelay(K_SYS_DFU_DELAY_MS);
    NVIC_SystemReset();
    return true;
}
