#include "KCmd.h"

#include "KDefine.h"
#include "KSdcard.h"
#include "fatfs.h"

static bool KSdCmd_Check(const char *operation, const FRESULT result)
{
    if (result == FR_OK)
    {
        return true;
    }

    const char *reason = "FatFs error";
    if (KSd_HasFault())
    {
        reason = "transfer fault, reboot required";
    }
    else if (result == FR_NOT_READY)
    {
        reason = "card not ready, check card and retry";
    }
    else if (result == FR_NO_FILESYSTEM)
    {
        reason = "no supported FAT volume";
    }
    else if (result == FR_EXIST)
    {
        reason = "file exists, not overwritten";
        if (strcmp(operation, K_SD_TEXT_PATH) == 0)
        {
            reason = "file exists, not overwritten. Use sd write -f [text] to replace";
        }
    }
    else if (result == FR_NO_FILE)
    {
        reason = "file not found";
    }
    KCmd_Printf("sd %s: %s (FR=%u)\r\n", operation, reason, (unsigned)result);
    return false;
}

static bool KSdCmd_Ready(const bool requireMount)
{
    if (retSD != 0U)
    {
        KCmd_Printf("sd driver registration failed\r\n");
        return false;
    }
    if (KSd_HasFault())
    {
        KCmd_Printf("sd transfer fault, reboot required\r\n");
        return false;
    }
    if (requireMount && SDFatFS.fs_type == 0U)
    {
        KCmd_Printf("run sd mount first\r\n");
        return false;
    }
    return true;
}

static bool KSdCmd_Write(const char *path, const void *data, const UINT size, const BYTE createMode)
{
    if (!KSdCmd_Check(path, f_open(&SDFile, path, FA_WRITE | createMode)))
    {
        return false;
    }

    UINT written = 0;
    bool ok = KSdCmd_Check("write", f_write(&SDFile, data, size, &written));
    if (ok && written != size)
    {
        KCmd_Printf("sd short write: %u/%u bytes, check free space\r\n", written, size);
        ok = false;
    }
    if (ok)
    {
        ok = KSdCmd_Check("sync", f_sync(&SDFile));
    }
    const bool closed = KSdCmd_Check("close", f_close(&SDFile));
    return ok && closed;
}

static bool KSdCmd_Read(const char *path, void *data, const UINT capacity, UINT *size)
{
    if (!KSdCmd_Check(path, f_open(&SDFile, path, FA_READ)))
    {
        return false;
    }
    const bool fits = f_size(&SDFile) <= capacity;
    if (!fits)
    {
        KCmd_Printf("sd %s exceeds %u bytes\r\n", path, capacity);
    }
    const bool ok = fits && KSdCmd_Check("read", f_read(&SDFile, data, capacity, size));
    const bool closed = KSdCmd_Check("close", f_close(&SDFile));
    return ok && closed;
}

static uint8_t KSdCmd_Pattern(const UINT offset)
{
    // 같은 위치의 값도 섹터마다 달라야 섹터 순서 오류를 검출한다.
    const uint8_t pattern = (uint8_t)(offset + offset / K_SD_BLOCK_SIZE);
    return pattern;
}

K_COMMAND_GROUP(sd, "SD card and FAT filesystem")

K_RELEASE_COMMAND(sd, info, "", "show card capacity and mount state")
{
    if (*args != '\0')
    {
        return false;
    }
    DWORD sectors = 0;
    if (!KSdCmd_Ready(false))
    {
        return true;
    }
    if (disk_initialize(0) != 0U || disk_ioctl(0, CTRL_SYNC, NULL) != RES_OK ||
        disk_ioctl(0, GET_SECTOR_COUNT, &sectors) != RES_OK)
    {
        const char *reason = KSd_HasFault() ? "transfer fault, reboot required" : "card not ready, check card and retry";
        KCmd_Printf("sd %s\r\n", reason);
        return true;
    }
    KCmd_Printf("sd %lu MiB, %lu sectors x %u bytes, %s\r\n",
                (unsigned long)(sectors / (1024U * 1024U / K_SD_BLOCK_SIZE)), (unsigned long)sectors,
                K_SD_BLOCK_SIZE, SDFatFS.fs_type != 0U ? "mounted" : "unmounted");
    return true;
}

K_RELEASE_COMMAND(sd, mount, "", "mount the FAT volume")
{
    if (*args != '\0')
    {
        return false;
    }
    if (!KSdCmd_Ready(false))
    {
        return true;
    }
    if (SDFatFS.fs_type != 0U)
    {
        KCmd_Printf("sd already mounted\r\n");
    }
    else if (KSdCmd_Check("mount", KSd_Mount()))
    {
        KCmd_Printf("sd mounted %s\r\n", SDPath);
    }
    return true;
}

K_RELEASE_COMMAND(sd, ls, "", "list root directory (8.3 names)")
{
    if (*args != '\0')
    {
        return false;
    }
    DIR dir;
    FILINFO entry;
    if (!KSdCmd_Ready(true) || !KSdCmd_Check("opendir", f_opendir(&dir, SDPath)))
    {
        return true;
    }
    unsigned long count = 0;
    while (KSdCmd_Check("readdir", f_readdir(&dir, &entry)))
    {
        if (entry.fname[0] == '\0')
        {
            KCmd_Printf("%lu entries\r\n", count);
            break;
        }
        KCmd_Printf("%s %12s %lu\r\n", (entry.fattrib & AM_DIR) ? "DIR " : "FILE", entry.fname,
                    (unsigned long)entry.fsize);
        ++count;
    }
    KSdCmd_Check("closedir", f_closedir(&dir));
    return true;
}

K_RELEASE_COMMAND(sd, write, "[-f] [text]", "write " K_SD_TEXT_PATH " (-f overwrites existing contents)")
{
    BYTE createMode = FA_CREATE_NEW;
    if (strncmp(args, "-f", 2) == 0 && (args[2] == ' ' || args[2] == '\0'))
    {
        createMode = FA_CREATE_ALWAYS;
        args += 2;
        args += strspn(args, " ");
    }

    const char *const text = *args == '\0' ? "KCCI-Drone SD test" : args;
    const UINT size = strlen(text);
    if (KSdCmd_Ready(true) && KSdCmd_Write(K_SD_TEXT_PATH, text, size, createMode))
    {
        KCmd_Printf("sd wrote %u bytes to %s\r\n", size, K_SD_TEXT_PATH);
    }
    return true;
}

K_RELEASE_COMMAND(sd, read, "", "read " K_SD_TEXT_PATH " created by sd write")
{
    if (*args != '\0')
    {
        return false;
    }
    char text[K_CMD_LINE_SIZE];
    UINT size = 0;
    if (KSdCmd_Ready(true) && KSdCmd_Read(K_SD_TEXT_PATH, text, sizeof(text) - 1U, &size))
    {
        for (UINT i = 0; i < size; ++i)
        {
            if ((uint8_t)text[i] < ' ' || text[i] == 0x7F)
            {
                text[i] = '.';
            }
        }
        text[size] = '\0';
        KCmd_Printf("sd read %u bytes: %s\r\n", size, text);
    }
    return true;
}

K_RELEASE_COMMAND(sd, test, "", "create, verify and remove a new " K_SD_TEST_PATH)
{
    // 중간 버퍼보다 한 섹터 큰 요청을 보내되 AppTask 스택은 사용하지 않는다.
    static uint8_t data[(K_SD_BUFFER_BLOCKS + 1U) * K_SD_BLOCK_SIZE];
    if (*args != '\0')
    {
        return false;
    }
    if (!KSdCmd_Ready(true))
    {
        return true;
    }
    for (UINT i = 0; i < sizeof(data); ++i)
    {
        data[i] = KSdCmd_Pattern(i);
    }
    if (!KSdCmd_Write(K_SD_TEST_PATH, data, sizeof(data), FA_CREATE_NEW))
    {
        return true;
    }

    memset(data, 0, sizeof(data));
    UINT size = 0;
    if (!KSdCmd_Read(K_SD_TEST_PATH, data, sizeof(data), &size))
    {
        return true;
    }
    if (size != sizeof(data))
    {
        KCmd_Printf("sd test FAIL: read %u/%u bytes\r\n", size, (unsigned)sizeof(data));
        return true;
    }
    for (UINT i = 0; i < size; ++i)
    {
        if (data[i] != KSdCmd_Pattern(i))
        {
            KCmd_Printf("sd test FAIL: mismatch at byte %u\r\n", i);
            return true;
        }
    }
    if (KSdCmd_Check("unlink", f_unlink(K_SD_TEST_PATH)))
    {
        KCmd_Printf("sd test PASS: verified %u bytes\r\n", size);
    }
    return true;
}

K_RELEASE_COMMAND(sd, unmount, "", "unmount before removing the card")
{
    if (*args != '\0')
    {
        return false;
    }
    if (KSd_Unmount())
    {
        KCmd_Printf("sd unmounted\r\n");
    }
    else
    {
        KCmd_Printf("sd unmount failed\r\n");
    }
    return true;
}
