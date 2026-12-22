#include "KCmd.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>

#include "KGpioCmd.h"
#include "KImuCmd.h"
#include "KMotorCmd.h"
#include "KSysCmd.h"
#include "KUsb.h"

/* 가장 긴 명령 한 줄 + '\0' */
#define K_CMD_LINE_SIZE    64
/* 가장 긴 이름·숫자 인자("-2147483648") + '\0' */
#define K_CMD_TOKEN_SIZE   12
/* 응답 한 번의 최대 길이. 넘치는 부분은 잘린다. */
#define K_CMD_OUTPUT_SIZE  128
#define K_CMD_ASCII_DELETE 0x7F

/* 명령 그룹 등록: K<이름>Cmd.c/.h를 만들고 여기에 한 줄 추가한다. */
static const KCmdGroupGetter GROUPS[] = {
    KSysCmd_Get,
    KImuCmd_Get,
    KGpioCmd_Get,
    KMotorCmd_Get,
};

/* 아래 상태는 KCmd_ProcessChar()를 호출하는 태스크 하나만 쓴다. */
static char line[K_CMD_LINE_SIZE];
static uint8_t lineLength = 0;
static bool lineOverflow = false;
static bool lastWasCR = false;

static const char *KCmd_NextToken(const char *p, char *token, uint8_t size)
{
    while (*p == ' ')
    {
        ++p;
    }

    uint8_t n = 0;
    bool truncated = false;
    while (*p != '\0' && *p != ' ')
    {
        if (n < size - 1)
        {
            token[n++] = *p;
        }
        else
        {
            truncated = true;
        }
        ++p;
    }
    token[n] = '\0';
    return truncated ? NULL : p;
}

/* path: 이 명령까지 오는 그룹 이름 (예: "imu calib") */
static void KCmd_PrintCommand(const char *prefix, const char *path, const KCmd *command)
{
    const char *const separator = command->usage[0] == '\0' ? "" : " ";
    KCmd_Printf("%s%s %s%s%s - %s\r\n", prefix, path, command->name, separator, command->usage, command->desc);
}

static const KCmd *KCmd_Find(const KCmdGroup *group, const char *name)
{
    for (uint8_t i = 0; i < group->commandCount; ++i)
    {
        if (strcasecmp(name, group->commands[i].name) == 0)
        {
            return &group->commands[i];
        }
    }
    return NULL;
}

/* 하위 그룹이 있으면 한 단계씩 내려가며 명령을 찾는다. 매번 토큰을 하나씩 쓰므로 반드시 끝난다. */
static void KCmd_ExecuteGroup(KCmdGroup group, const char *args)
{
    /* 입력한 이름들만 이어 붙이므로 한 줄 길이를 넘지 않는다. */
    char path[K_CMD_LINE_SIZE];
    int pathLength = snprintf(path, sizeof(path), "%s", group.name);

    while (1)
    {
        char token[K_CMD_TOKEN_SIZE];
        const char *const next = KCmd_NextToken(args, token, sizeof(token));
        const KCmd *const command = next == NULL ? NULL : KCmd_Find(&group, token);
        if (command == NULL)
        {
            for (uint8_t i = 0; i < group.commandCount; ++i)
            {
                KCmd_PrintCommand("  ", path, &group.commands[i]);
            }
            return;
        }

        args = next;
        if (command->subGroup == NULL)
        {
            while (*args == ' ')
            {
                ++args;
            }
            if (command->handler == NULL || !command->handler(args))
            {
                KCmd_PrintCommand("usage: ", path, command);
            }
            return;
        }

        pathLength += snprintf(path + pathLength, sizeof(path) - (size_t)pathLength, " %s", command->name);
        group = command->subGroup();
    }
}

static void KCmd_Execute(const char *args)
{
    char token[K_CMD_TOKEN_SIZE];
    const char *p = KCmd_NextToken(args, token, sizeof(token));

    for (uint8_t i = 0; p != NULL && i < K_CMD_COUNT(GROUPS); ++i)
    {
        const KCmdGroup group = GROUPS[i]();
        if (strcasecmp(token, group.name) == 0)
        {
            KCmd_ExecuteGroup(group, p);
            return;
        }
    }

    KCmd_Printf("commands:\r\n");
    for (uint8_t i = 0; i < K_CMD_COUNT(GROUPS); ++i)
    {
        const KCmdGroup group = GROUPS[i]();
        KCmd_Printf("  %s <command> - %s\r\n", group.name, group.desc);
    }
}

void KCmd_ProcessChar(char c)
{
    /* \r\n 으로 들어오면 \n 은 이미 처리한 줄바꿈이라 무시한다. */
    if (c == '\n' && lastWasCR)
    {
        lastWasCR = false;
        return;
    }
    lastWasCR = (c == '\r');

    /* 백스페이스 (터미널에 따라 0x08 또는 0x7F) */
    if (c == '\b' || c == K_CMD_ASCII_DELETE)
    {
        if (lineLength > 0 && !lineOverflow)
        {
            --lineLength;
            KCmd_Printf("\b \b");
        }
        return;
    }

    if (c == '\r' || c == '\n')
    {
        KCmd_Printf("\r\n");
        line[lineLength] = '\0';
        if (lineOverflow)
        {
            KCmd_Printf("command too long\r\n");
        }
        else if (lineLength > 0)
        {
            KCmd_Execute(line);
        }
        lineLength = 0;
        lineOverflow = false;
        return;
    }

    KCmd_Printf("%c", c);

    /* '\0' 자리 1바이트를 남겨둔다. 넘치면 줄바꿈까지 버린다. */
    if (lineLength < K_CMD_LINE_SIZE - 1)
    {
        line[lineLength++] = c;
    }
    else
    {
        lineOverflow = true;
    }
}

void KCmd_Printf(const char *format, ...)
{
    char buffer[K_CMD_OUTPUT_SIZE];

    va_list args;
    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (length <= 0)
    {
        return;
    }
    if (length > K_CMD_OUTPUT_SIZE - 1)
    {
        length = K_CMD_OUTPUT_SIZE - 1;
    }
    KUsb_Write((const uint8_t *)buffer, (uint16_t)length);
}

bool KCmd_NextInt(const char **args, int32_t min, int32_t max, int32_t *value)
{
    char token[K_CMD_TOKEN_SIZE];
    const char *const next = KCmd_NextToken(*args, token, sizeof(token));
    if (next == NULL || token[0] == '\0')
    {
        return false;
    }

    char *end;
    errno = 0;
    const long number = strtol(token, &end, 10);
    if (*end != '\0' || errno == ERANGE || number < min || number > max)
    {
        return false;
    }

    *value = (int32_t)number;
    *args = next;
    return true;
}

bool KCmd_NextWord(const char **args, char *word, uint8_t size)
{
    const char *const next = KCmd_NextToken(*args, word, size);
    if (next == NULL || word[0] == '\0')
    {
        return false;
    }

    *args = next;
    return true;
}
