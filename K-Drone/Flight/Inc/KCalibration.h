#pragma once

#include <stdbool.h>
#include "KImu.h"
#include "KMath.h"

/* 정지 상태 평균을 모으는 결과 */
typedef enum
{
    K_CALIBRATION_COLLECTING,
    K_CALIBRATION_MOVING,
    K_CALIBRATION_DONE
} KCalibrationResult;

/* IMU를 1초(1ms마다 1000번) 동안 모아 평균을 낸다. 다 모았으면 DONE과 평균을, 그 사이 자이로가 흔들렸으면 MOVING을 돌려준다.
   DONE이나 MOVING이면 모은 값을 비워 다음 호출부터 다시 모은다. 모으는 상태가 하나뿐이므로 두 보정을 동시에 하지 않는다. */
KCalibrationResult KCalibration_CollectStill(const KImuData *data, KImuData *average);

/* 수평 바닥에서 모은 가속도 평균으로 수평 보정(기체 좌표 → 보드 좌표)을 구한다. 적용은 부르는 쪽이 한다.
   결과는 "LEVEL,..." 로그로 남긴다. 중력을 잴 수 없거나 10도보다 기울었으면 이유를 로그로 남기고 false를 돌려준다. */
bool KCalibration_GetLevelTrim(const KImuData *average, KQuat *trim);
