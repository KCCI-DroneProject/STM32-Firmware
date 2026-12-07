#pragma once

#include <stdbool.h>

// 스케줄러 시작 전에 main에서 호출한다. 대기는 HAL_Delay를 사용한다. (osDelay 사용 불가)
bool KApp_Init(void);

// 초기화 또는 스케줄러 시작 실패 시 main에서 호출한다. 일부만 초기화된 상태에서도 안전해야 한다.
void KApp_DeInit(void);

// CubeMX AppTask 진입 함수 (.ioc에서 Entry Function으로 지정)
void KApp_Task(void *argument);
