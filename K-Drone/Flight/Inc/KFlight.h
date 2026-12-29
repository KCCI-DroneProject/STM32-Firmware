#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KArming.h"
#include "KAttitude.h"
#include "KMotor.h"

/* 비행 태스크 주기. 자세 적분과 제어기 dt도 이 값으로 계산한다. */
#define K_FLIGHT_PERIOD_MS 1U
// TODO: 벤치 시험을 위해 스로틀을 50%로 제한한다, 테더 시험에서 제자리 비행 스로틀을 확인하면 올린다
#define K_FLIGHT_MAX_THROTTLE_PERCENT 50

/* 비행 태스크가 1ms마다 갱신하는 상태. */
typedef struct
{
    KQuat attitude;
    uint32_t failCount; // IMU 읽기 실패 횟수
    uint32_t lateCount; // 1ms 주기를 넘겨 바로 다음 주기를 실행한 횟수
    bool calibrated;    // 정지 보정이 끝나기 전에는 attitude가 의미 없다
    float throttle;     // 제어기에 넣은 스로틀(0~1)
    KArmState armState;
    bool flying; // 이륙했다고 본 상태. 이때만 제어기가 적분한다
    /* 제어기가 계산한 M1~M4 DShot 값. ARMING/ARMED일 때만 모터로 보낸다. */
    uint16_t motorOutputs[K_MOTOR_COUNT];
    /* roll, pitch, yaw 축이 모터에 더하고 뺀 크기(DShot 값). 믹서 계수 +1인 모터에 더해진다. */
    int16_t axisOutputs[3];
    uint8_t limits; // 출력 한계에 걸린 축 (K_ATT_CONTROL_LIMIT_*). 이 축은 적분이 커지지 않는다
} KFlightState;

/* 제어기에 쓸 스로틀(0~1, K_FLIGHT_MAX_THROTTLE_PERCENT까지)을 정한다. 0이면 적분을 비운다.
   시동 중에는 이 입력이 500ms 동안 없으면 해제되므로 계속 다시 불러야 한다. */
void KFlight_SetThrottle(float throttle);

/* 시동과 해제를 요청한다. 실제 검사와 전환은 비행 태스크가 하고 결과는 로그로 남긴다.
   시동 요청도 스로틀 입력으로 보아 입력 타임아웃을 다시 센다. */
void KFlight_RequestArm(void);
void KFlight_RequestDisarm(void);

/* 수평 보정을 요청한다. 해제 상태에서 1초 동안 가속도를 모아 지금 바닥을 수평으로 잡는다.
   결과는 "LEVEL,w,x,y,z,angle=" 로그(쿼터니언 × 1000000, 각 0.01도)로 남기고 재부팅 전까지 적용한다. */
void KFlight_RequestLevel(void);

/* ARMING 또는 ARMED이면 true. CLI 모터 시험을 막는 데 쓴다. */
bool KFlight_IsArmed(void);

/* 다른 태스크에서 최신 상태를 복사해 간다. */
void KFlight_GetState(KFlightState *state);

/* 한 주기 계산: IMU 읽기 → 정지 보정 또는 필터·자세 추정·제어기 계산 → 공유 상태 갱신.
   비행 태스크에서 K_FLIGHT_PERIOD_MS마다 부른다. */
void KFlight_Update(void);

/* 비행 태스크가 주기를 넘겼을 때 부른다. lateCount에 더해 다음 KFlight_Update 때 공유된다. */
void KFlight_CountLate(void);
