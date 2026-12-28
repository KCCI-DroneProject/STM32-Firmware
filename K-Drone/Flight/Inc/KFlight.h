#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAttitude.h"
#include "KMotor.h"

/* 비행 태스크 주기. 자세 적분과 제어기 dt도 이 값으로 계산한다. */
#define K_FLIGHT_PERIOD_MS 1U

/* 비행 태스크가 1ms마다 갱신하는 상태. */
typedef struct
{
    KAttitudeQuat attitude;
    uint32_t failCount; // IMU 읽기 실패 횟수
    uint32_t lateCount; // 1ms 주기를 넘겨 바로 다음 주기를 실행한 횟수
    bool calibrated;    // 정지 보정이 끝나기 전에는 attitude가 의미 없다
    float throttle;     // 제어기에 넣은 스로틀(0~1)
    /* 제어기가 계산한 M1~M4 DShot 값. 아직 모터로 보내지 않는다. */
    uint16_t motorOutputs[K_MOTOR_COUNT];
    /* roll, pitch, yaw 축이 모터에 더하고 뺀 크기(DShot 값). 믹서 계수 +1인 모터에 더해진다. */
    int16_t axisOutputs[3];
} KFlightState;

/* 제어기 계산에 쓸 스로틀(0~1)을 정한다. 0이면 계산 값도 0이고 적분을 비운다. */
void KFlight_SetThrottle(float throttle);

/* 다른 태스크에서 최신 상태를 복사해 간다. */
void KFlight_GetState(KFlightState *state);

/* 한 주기 계산: IMU 읽기 → 정지 보정 또는 필터·자세 추정·제어기 계산 → 공유 상태 갱신.
   비행 태스크에서 K_FLIGHT_PERIOD_MS마다 부른다. */
void KFlight_Update(void);

/* 비행 태스크가 주기를 넘겼을 때 부른다. lateCount에 더해 다음 KFlight_Update 때 공유된다. */
void KFlight_CountLate(void);
