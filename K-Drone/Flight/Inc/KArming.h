#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAttitude.h"
#include "KBattery.h"

/* 비행 시동 상태. ARMING은 ESC 준비(아이들 3초) 중이다. */
typedef enum
{
    K_ARM_DISARMED,
    K_ARM_ARMING,
    K_ARM_ARMED
} KArmState;

/* 시동 검사와 해제 판단에 쓰는 비행 상태 */
typedef struct
{
    KArmState state;
    bool calibrated;
    bool leveling;          // 수평 보정을 재는 중
    bool imuFailing;        // 마지막 IMU 읽기가 실패했다
    uint32_t imuAgeMs;      // 마지막으로 IMU를 읽은 뒤 지난 시간
    KQuat attitude;
    float throttle;          // 0~1
    uint32_t throttleAgeMs;  // 마지막 스로틀 입력 뒤 지난 시간
    uint32_t zeroThrottleMs; // ARMED에서 스로틀 0이 이어진 시간
    KBatteryState battery;   // 시동 검사에만 쓴다. 비행 중에는 저전압이어도 모터를 끄지 않는다
    uint8_t batteryPercent;  // 배터리 잔량 0~100. 시동 검사에만 쓴다
} KArmingInput;

/* 시동해도 되면 NULL, 아니면 거부 이유(로그용 문자열)를 돌려준다. */
const char *KArming_CheckArm(const KArmingInput *input);

/* ARMING/ARMED에서 안전 조건을 어겼으면 해제 이유, 아니면 NULL을 돌려준다. */
const char *KArming_CheckDisarm(const KArmingInput *input);
