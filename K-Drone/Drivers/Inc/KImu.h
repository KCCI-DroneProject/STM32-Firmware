#pragma once

#include <stdbool.h>

/* 보드의 IMU 두 개. 같은 기체 축으로 바꿔서 돌려주므로 값을 서로 비교할 수 있다. */
typedef enum
{
    K_IMU_BMI088 = 0, // SPI2
    K_IMU_BMI270,     // SPI3
    K_IMU_COUNT,
} KImuId;

/* 기체 좌표계(앞 x, 오른쪽 y, 아래 z) 기준 값. 수평으로 정지해 있으면 accZ는 약 -9.8이다. */
typedef struct
{
    float accX;  // m/s^2
    float accY;
    float accZ;
    float gyroX; // rad/s
    float gyroY;
    float gyroZ;
} KImuData;

/* 두 IMU를 확인하고 설정한다. 하나라도 실패하면 false지만 성공한 IMU는 읽을 수 있다.
   HAL_Delay를 쓰므로 스케줄러 시작 전 KApp_Init에서 한 번 호출한다.
   마지막에 뮤텍스를 만들어 스케줄러 시작 전까지 인터럽트가 막히므로, KApp_Init의 마지막 초기화로 둔다. */
bool KImu_Init(void);

/* 가속도와 자이로를 한 번 읽는다. 그 IMU의 초기화가 실패했거나, SPI 오류거나, 데이터가 모두 0x00 또는 0xFF면 false를 반환한다.
   여러 태스크에서 불러도 되며, 다른 태스크가 읽는 중이면 끝날 때까지 기다린다. (최대 10ms) */
bool KImu_Read(KImuId id, KImuData *data);
