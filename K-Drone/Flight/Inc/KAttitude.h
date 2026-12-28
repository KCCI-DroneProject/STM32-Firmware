#pragma once

#include "KImu.h"

/* 기체 좌표(앞 x, 오른쪽 y, 아래 z)를 NED(북, 동, 아래) 좌표로 돌리는 해밀턴 쿼터니언.
   q와 -q는 같은 자세다. 오일러 각 변환은 받는 쪽(대시보드, Jetson)이 한다.
   축 방향: x +(roll)는 오른쪽이 내려감, y +(pitch)는 기수가 올라감, z +(yaw)는 위에서 보아 시계 방향 */
typedef struct
{
    float w;
    float x;
    float y;
    float z;
} KAttitudeQuat;

/* 정지 상태에서 모은 IMU 평균값으로 다시 시작한다.
   자이로 평균은 오프셋으로 빼고, 가속도로 처음 roll/pitch를 잡는다. yaw는 0에서 시작한다. */
void KAttitude_Reset(const KImuData *stillAverage);

/* 자이로를 적분하고 가속도로 기울기를 보정한다. (Mahony 필터) dt는 직전 호출부터 지난 시간(s)이다. */
void KAttitude_Update(const KImuData *imu, float dt);

/* 기체(프레임) 자세를 돌려준다. 보드 자세에 수평 보정을 곱한 값이다. */
void KAttitude_GetQuat(KAttitudeQuat *quat);

/* 수평 보정(기체 좌표 → 보드 좌표)을 바꾼다. 부팅 때는 KLevelTrim.h 값을 쓴다. */
void KAttitude_SetTrim(const KAttitudeQuat *trim);

/* 보드 좌표 벡터(자이로 각속도 등)를 기체 좌표로 돌린다. */
void KAttitude_RotateToVehicle(float vector[3]);
