#include "KApp.h"
#include "KDefine.h"
#include "FreeRTOS.h"
#include "task.h"

// 제어 루프 주기 (1ms = 1 kHz)
#define KAPP_PERIOD_MS 1

bool KApp_Init(void)
{
    // 모듈 초기화는 모터(출력 0)부터 추가하고, 실패하면 false를 반환한다.
    return true;
}

void KApp_DeInit(void)
{
    // 모듈 정리는 모터 정지(출력 0)부터 추가한다.
}

static void KApp_Update(void)
{
}

void KApp_Task(void *argument)
{
    (void)argument;

    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
