#include "KLogger.h"

#include <stdarg.h>
#include <stdio.h>

#include "KUsb.h"
#include "main.h"

/* 한 줄 최대 길이. 넘치는 부분은 잘린다. */
#define K_LOG_BUFFER_SIZE    128
/* 출력하기 전까지 쌓아둘 수 있는 줄 수. 넘치면 버리고 개수만 센다. */
#define K_LOG_BUFFER_LINES   64
#define K_LOG_DROP_REPORT_MS 1000

static const char *const LEVEL_NAMES[] = {"", "E", "W", "I", "D"};

/* 스케줄러 시작 전에도 로그를 남길 수 있도록 FreeRTOS 큐 대신 링버퍼를 쓴다. 인터럽트를 막고 접근한다. */
static char logLines[K_LOG_BUFFER_LINES][K_LOG_BUFFER_SIZE];
static uint32_t writeCount = 0;
static uint32_t readCount = 0;
static KLogLevel logLevel = K_LOG_LEVEL_DEBUG;
/* 여러 태스크가 늘리므로 atomic으로만 접근한다. */
static uint32_t droppedCount = 0;

static bool KLogger_CanOutput(void)
{
    const uint32_t interruptNumber = __get_IPSR();
    return interruptNumber == 0U;
}

static bool KLogger_Push(const char *line)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool hasSpace = (writeCount - readCount) < K_LOG_BUFFER_LINES;
    if (hasSpace)
    {
        memcpy(logLines[writeCount % K_LOG_BUFFER_LINES], line, K_LOG_BUFFER_SIZE);
        writeCount++;
    }
    __set_PRIMASK(primask);
    return hasSpace;
}

static bool KLogger_Pop(char *line)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool hasLine = writeCount != readCount;
    if (hasLine)
    {
        memcpy(line, logLines[readCount % K_LOG_BUFFER_LINES], K_LOG_BUFFER_SIZE);
        readCount++;
    }
    __set_PRIMASK(primask);
    return hasLine;
}

static void KLogger_ReportDropped(void)
{
    static uint32_t lastReportTick = 0;

    const uint32_t now = HAL_GetTick();
    if (now - lastReportTick < K_LOG_DROP_REPORT_MS)
    {
        return;
    }

    const uint32_t count = __atomic_exchange_n(&droppedCount, 0, __ATOMIC_RELAXED);
    if (count > 0)
    {
        lastReportTick = now;
        /* 버퍼를 비우는 쪽에서 부르므로 버퍼를 거치지 않고 바로 출력한다. */
        char buffer[K_LOG_BUFFER_SIZE];
        const int length = snprintf(buffer, sizeof(buffer), "[%lu][W] %lu logs dropped\r\n", (unsigned long)now, (unsigned long)count);
        KUsb_Write((const uint8_t *)buffer, (uint16_t)length);
    }
}

void KLogger_Update(void)
{
    /* 터미널이 열릴 때까지 버퍼에 보관해야 부팅 로그를 볼 수 있다. */
    if (!KUsb_IsOpen())
    {
        return;
    }

    char buffer[K_LOG_BUFFER_SIZE];
    const bool hasLine = KLogger_Pop(buffer);
    if (hasLine)
    {
        KUsb_Write((const uint8_t *)buffer, (uint16_t)strlen(buffer));
    }
    KLogger_ReportDropped();
}

void KLogger_SetLevel(KLogLevel level)
{
    logLevel = level > K_LOG_LEVEL_DEBUG ? K_LOG_LEVEL_DEBUG : level;
}

KLogLevel KLogger_GetLevel(void)
{
    return logLevel;
}

void KLogger_Printf(KLogLevel level, const char *function, const char *format, ...)
{
    if (level == K_LOG_LEVEL_NONE || level > logLevel || !KLogger_CanOutput())
    {
        return;
    }

    /* 줄바꿈 2바이트 자리를 남겨두고 본문을 채운다. */
    char buffer[K_LOG_BUFFER_SIZE];
    const int bodySize = K_LOG_BUFFER_SIZE - 2;
    int length = snprintf(buffer, (size_t)bodySize, "[%lu][%s] %s: ", (unsigned long)HAL_GetTick(), LEVEL_NAMES[level], function);

    va_list args;
    va_start(args, format);
    const int written = vsnprintf(buffer + length, (size_t)(bodySize - length), format, args);
    va_end(args);
    if (written > 0)
    {
        length += written;
    }
    if (length > bodySize - 1)
    {
        length = bodySize - 1;
    }

    buffer[length++] = '\r';
    buffer[length++] = '\n';
    buffer[length] = '\0';
    const bool isStored = KLogger_Push(buffer);
    if (!isStored)
    {
        __atomic_fetch_add(&droppedCount, 1, __ATOMIC_RELAXED);
    }
}
