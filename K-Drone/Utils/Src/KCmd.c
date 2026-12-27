#include "KCmd.h"

#include "KUsb.h"

#define K_CMD_ASCII_DELETE 0x7F

/* 등록된 명령 목록. main() 전에만 바뀐다. */
static KCmdItem *firstItem = NULL;
static KCmdItem *lastItem = NULL;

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

static void KCmd_PrintItem(const char *prefix, const KCmdItem *item)
{
    const char *const separator = item->usage[0] == '\0' ? "" : " ";
    KCmd_Printf("%s%s %s%s%s - %s\r\n", prefix, item->group, item->name, separator, item->usage, item->desc);
}

static void KCmd_Execute(const char *args)
{
    char group[K_CMD_TOKEN_SIZE];
    char name[K_CMD_TOKEN_SIZE];
    const bool hasGroup = KCmd_NextWord(&args, group, sizeof(group));
    /* 한 단어만 입력하면 name은 ""이고, 이름을 비운 명령과 일치한다. 이름이 너무 길면 NULL이다. */
    const char *const rest = hasGroup ? KCmd_NextToken(args, name, sizeof(name)) : NULL;

    bool isKnownGroup = false;
    for (const KCmdItem *item = firstItem; item != NULL; item = item->next)
    {
        if (!hasGroup || strcasecmp(group, item->group) != 0)
        {
            continue;
        }
        isKnownGroup = true;
        if (rest != NULL && item->handler != NULL && strcasecmp(name, item->name) == 0)
        {
            const bool isValid = item->handler(rest + strspn(rest, " "));
            if (!isValid)
            {
                KCmd_PrintItem("usage: ", item);
            }
            return;
        }
    }

    /* 없는 명령이면 그 그룹의 명령을, 없는 그룹이면 그룹 목록을 보여준다. */
    if (!isKnownGroup)
    {
        KCmd_Printf("commands:\r\n");
    }
    for (const KCmdItem *item = firstItem; item != NULL; item = item->next)
    {
        const bool isGroupItem = item->handler == NULL;
        const bool isListed = isKnownGroup ? !isGroupItem && strcasecmp(group, item->group) == 0 : isGroupItem;
        if (isListed)
        {
            KCmd_PrintItem("  ", item);
        }
    }
}

void KCmd_Register(KCmdItem *item)
{
    if (firstItem == NULL)
    {
        firstItem = item;
    }
    else
    {
        lastItem->next = item;
    }
    lastItem = item;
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
