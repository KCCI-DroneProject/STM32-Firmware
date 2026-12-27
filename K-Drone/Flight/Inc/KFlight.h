#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAttitude.h"

/* 비행 태스크가 1ms마다 갱신하는 상태. */
typedef struct
{
    KAttitudeEuler euler;
    uint32_t failCount; // IMU 읽기 실패 횟수
    uint32_t lateCount; // 1ms 주기를 넘겨 바로 다음 주기를 실행한 횟수
    bool calibrated;    // 정지 보정이 끝나기 전에는 euler가 의미 없다
} KFlightState;

/* 다른 태스크에서 최신 상태를 복사해 간다. */
void KFlight_GetState(KFlightState *state);

void KFlight_Task(void *argument);
