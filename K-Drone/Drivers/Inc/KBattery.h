#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    K_BATTERY_NOT_DETECTED, // 배터리가 없거나(USB 전원만) 전압을 읽지 못했다
    K_BATTERY_OK,
    K_BATTERY_SAG,          // 셀 전압이 낮지만 아직 경고 시간이 지나지 않았다
    K_BATTERY_LOW,          // 저전압 경고. 배터리를 뺄 때까지 유지한다
    K_BATTERY_CRITICAL      // 위험 전압 경고. 배터리를 뺄 때까지 유지한다
} KBatteryState;

typedef struct
{
    KBatteryState state;
    uint32_t packMv;       // 배터리 전압 (저역통과)
    uint32_t cellMv;       // 셀 평균 전압
    uint32_t currentPinMv; // 전류 센서 핀(PC1) 전압. 100ms 평균
    uint32_t currentMa;    // 전류. 100ms 평균
    uint32_t usedMah;      // 완전 충전 상태부터 쓴 용량
    uint8_t percent;       // 잔량 0~100. 배터리가 없으면 0, ADC를 읽지 못한 동안은 마지막 값
    uint32_t failCount;    // ADC 읽기 실패 횟수
} KBatteryStatus;

/* ADC를 보정한다. HAL_Delay처럼 HAL 틱을 쓰므로 FreeRTOS 객체를 만들기 전에 부른다. */
bool KBattery_Init(void);
/* AppTask에서 매 주기 부른다. 전압과 전류를 읽고 100ms마다 평균으로 잔량을 구하며, 저전압이면 빨간 LED를 깜빡인다.
   armed는 비행 시동 상태다. 모터는 건드리지 않는다. */
void KBattery_Update(bool armed);
/* 아무 태스크에서나 부를 수 있다. */
void KBattery_GetStatus(KBatteryStatus *status);
