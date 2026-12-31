#include "KAppTask.h"

#include "FreeRTOS.h"
#include "KApp.h"
#include "KDefine.h"
#include "KLogger.h"
#include "KSdcard.h"
#include "KUsb.h"
#include "task.h"

/* AppTask: USB 터미널(CLI), SD카드 파일 입출력, 배터리 갱신과 로그 출력
   - 우선순위 osPriorityNormal(24), 스택 512 words. FlightTask(32)보다 낮다.
   - KAPP_PERIOD_MS(1ms)마다 KApp_Update를 불러 터미널 입력, 명령 반복 출력, 로그(Debug)를 처리한다.
   - USB 전송과 SD카드 입출력 대기 중에는 터미널 처리와 배터리 갱신이 지연될 수 있다.
   - 이 파일은 주기만 맡는다. 처리는 App/KApp.c에 있다. */
void KApp_Task(void *argument)
{
    (void)argument;

    // CubeMX는 USB 초기화를 weak KApp_Task 안에 생성하므로, 그 태스크를 대체하는 여기서 호출한다.
    KUsb_Init();

    // 카드가 없어도 AppTask를 계속 실행한다. 삽입 후 sd mount 명령으로 재시도한다.
    const FRESULT mountResult = KSd_Mount();
    if (mountResult != FR_OK)
    {
        KLOG_WARN("SD mount failed (FR=%u)", (unsigned)mountResult);
    }

    TickType_t lastWakeTick = xTaskGetTickCount();
    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
