#pragma once

// 스케줄러 시작 전에 main에서 호출한다. 대기는 HAL_Delay를 사용한다. (osDelay 사용 불가)
bool KApp_Init(void);

// 초기화 또는 스케줄러 시작 실패 시, 그리고 DFU로 재부팅하기 전에 호출한다. 일부만 초기화된 상태에서도 안전해야 한다.
void KApp_DeInit(void);

// AppTask에서 KAPP_PERIOD_MS마다 호출한다. USB 터미널 입력을 처리하고 명령 반복 출력과 로그(Debug)를 내보낸다.
void KApp_Update(void);
