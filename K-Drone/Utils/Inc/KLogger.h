#pragma once

#include "KDefine.h"

/* 로그 레벨: 숫자가 클수록 자세하다. 설정 레벨보다 큰 로그는 버린다. */
typedef enum
{
    K_LOG_LEVEL_NONE = 0,
    K_LOG_LEVEL_ERROR,
    K_LOG_LEVEL_WARN,
    K_LOG_LEVEL_INFO,
    K_LOG_LEVEL_DEBUG,
} KLogLevel;

/* 큐에 넣고 바로 돌아온다. 아무 태스크에서나 쓸 수 있다. (ISR에서는 버린다) */
#define KLOG_ERROR(...) (K_DEBUG ? KLogger_Printf(K_LOG_LEVEL_ERROR, __VA_ARGS__) : (void)0)
#define KLOG_WARN(...)  (K_DEBUG ? KLogger_Printf(K_LOG_LEVEL_WARN, __VA_ARGS__) : (void)0)
#define KLOG_INFO(...)  (K_DEBUG ? KLogger_Printf(K_LOG_LEVEL_INFO, __VA_ARGS__) : (void)0)
#define KLOG_DEBUG(...) (K_DEBUG ? KLogger_Printf(K_LOG_LEVEL_DEBUG, __VA_ARGS__) : (void)0)

void KLogger_Init(void);
/* 큐에 쌓인 로그를 한 줄 출력한다. KApp_Task에서만 호출한다. */
void KLogger_Update(void);
void KLogger_SetLevel(KLogLevel level);
/* 직접 부르지 말고 KLOG_*를 쓴다. (Release에서 제거됨) */
void KLogger_Printf(KLogLevel level, const char *format, ...) __attribute__((format(printf, 2, 3)));

KLogLevel KLogger_GetLevel(void);
