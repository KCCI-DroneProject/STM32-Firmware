#pragma once

#include "main.h"

/* 사용할 UART를 연결하고 인터럽트 수신을 시작한다. 한 번만 호출한다. */
bool KUart_Init(UART_HandleTypeDef *huart);

/* 받은 데이터가 있으면 1바이트를 꺼낸다. 없으면 기다리지 않고 false를 반환한다. */
bool KUart_Read(uint8_t *data);

/* 전송이 끝날 때까지 기다린다. ISR에서 호출하지 않는다. 보호 장치가 없으므로 KApp_Task에서만 호출한다. */
bool KUart_Write(const uint8_t *data, uint16_t size);
