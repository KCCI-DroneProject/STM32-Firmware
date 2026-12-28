#include "KFlightTask.h"

#include "FreeRTOS.h"
#include "KFlight.h"
#include "KMotor.h"
#include "task.h"

/* FlightTask: 비행 제어 루프
   - 우선순위 osPriorityAboveNormal(32), 스택 1024 words. AppTask(24)보다 높다.
   - K_FLIGHT_PERIOD_MS(1ms)마다 KFlight_Update(IMU 읽기, 자세 추정, 제어기 계산) 다음에
     KMotor_Update(DShot 전송, 모터 타임아웃 확인)를 불러 계산과 모터 출력 순서를 고정한다.
   - 이 파일은 주기만 맡는다. 계산과 상태는 Flight/KFlight.c, Drivers/KMotor.c에 있다. */
void KFlight_Task(void *argument)
{
    (void)argument;

    TickType_t lastWakeTick = xTaskGetTickCount();
    while (1)
    {
        KFlight_Update();
        KMotor_Update();

        // 주기를 넘기면 기다리지 않고 바로 다음 주기를 실행해 따라잡는다. 적분은 1ms 간격으로 계속한다.
        if (xTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(K_FLIGHT_PERIOD_MS)) == pdFALSE)
        {
            KFlight_CountLate();
        }
    }
}
