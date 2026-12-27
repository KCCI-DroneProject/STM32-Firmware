#pragma once

#include "KImu.h"

/* 기체 좌표계(앞 x, 오른쪽 y, 아래 z) 기준 오일러 각(rad). yaw → pitch → roll 순서로 돌린 각이다.
   roll +: 오른쪽이 내려감, pitch +: 기수가 올라감, yaw +: 위에서 보아 시계 방향 */
typedef struct
{
    float roll;
    float pitch;
    float yaw;
} KAttitudeEuler;

/* 정지 상태에서 모은 IMU 평균값으로 다시 시작한다.
   자이로 평균은 오프셋으로 빼고, 가속도로 처음 roll/pitch를 잡는다. yaw는 0에서 시작한다. */
void KAttitude_Reset(const KImuData *stillAverage);

/* 자이로를 적분하고 가속도로 기울기를 보정한다. (Mahony 필터) dt는 직전 호출부터 지난 시간(s)이다. */
void KAttitude_Update(const KImuData *imu, float dt);

void KAttitude_GetEuler(KAttitudeEuler *euler);
