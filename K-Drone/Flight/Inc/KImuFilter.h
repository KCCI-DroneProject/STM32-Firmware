#pragma once

#include "KImu.h"

/* IMU 6축에 거는 2차 버터워스 저역통과 필터. (ArduPilot LowPassFilter2p와 같은 식)
   계수는 sampleHz 주기로 부른다고 가정하고 만든다. cutoffHz는 sampleHz의 절반보다 작아야 한다.
   initial 값에서 이미 안정된 상태로 시작해, 처음 몇 샘플이 0에서 끌려 올라오지 않는다. */
void KImuFilter_Reset(float sampleHz, float cutoffHz, const KImuData *initial);

/* data를 걸러진 값으로 바꾼다. */
void KImuFilter_Apply(KImuData *data);
