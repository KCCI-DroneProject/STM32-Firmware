#include "KAppTask.h"

#include "FreeRTOS.h"
#include "KApp.h"
#include "KDefine.h"
#include "KUsb.h"
#include "task.h"

/* AppTask: USB 터미널(CLI)과 로그 출력
   - 우선순위 osPriorityNormal(24), 스택 512 words. FlightTask(32)보다 낮다.
   - KAPP_PERIOD_MS(1ms)마다 KApp_Update를 불러 터미널 입력, 명령 반복 출력, 로그(Debug)를 처리한다.
   - USB 전송은 타임아웃까지 늦어질 수 있어 비행 제어와 태스크를 나눈다. 늦어져도 다음 주기에 따라잡을 필요는 없다.
   - 이 파일은 주기만 맡는다. 처리는 App/KApp.c에 있다. */
void KApp_Task(void *argument)
{
    (void)argument;

    // CubeMX는 USB 초기화를 weak KApp_Task 안에 생성하므로, 그 태스크를 대체하는 여기서 호출한다.
    KUsb_Init();

    TickType_t lastWakeTick = xTaskGetTickCount();
    while (1)
    {
        KApp_Update();
        xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(KAPP_PERIOD_MS));
    }
}
