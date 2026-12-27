#include "KImuFilter.h"

#include <math.h>

#define K_IMU_FILTER_AXES  6
#define K_IMU_FILTER_PI    3.14159265f
#define K_IMU_FILTER_SQRT2 1.41421356f /* 버터워스는 Q = 1/√2 */

/* 모든 축이 같은 계수를 쓰고, 축마다 직접형 II 지연값 두 개를 둔다. */
static float b0;
static float b1;
static float b2;
static float a1;
static float a2;
static float delay1[K_IMU_FILTER_AXES];
static float delay2[K_IMU_FILTER_AXES];

static void KImuFilter_GetAxes(KImuData *data, float *axes[K_IMU_FILTER_AXES])
{
    axes[0] = &data->accX;
    axes[1] = &data->accY;
    axes[2] = &data->accZ;
    axes[3] = &data->gyroX;
    axes[4] = &data->gyroY;
    axes[5] = &data->gyroZ;
}

void KImuFilter_Reset(const float sampleHz, const float cutoffHz, const KImuData *initial)
{
    // 아날로그 필터를 쌍선형 변환한 계수. 0Hz 이득은 b0+b1+b2 = 1+a1+a2 라서 1이다.
    const float ohm = tanf(K_IMU_FILTER_PI * cutoffHz / sampleHz);
    const float ohm2 = ohm * ohm;
    const float c = 1.0f + K_IMU_FILTER_SQRT2 * ohm + ohm2;
    b0 = ohm2 / c;
    b1 = 2.0f * b0;
    b2 = b0;
    a1 = 2.0f * (ohm2 - 1.0f) / c;
    a2 = (1.0f - K_IMU_FILTER_SQRT2 * ohm + ohm2) / c;

    KImuData start = *initial;
    float *axes[K_IMU_FILTER_AXES];
    KImuFilter_GetAxes(&start, axes);
    for (int i = 0; i < K_IMU_FILTER_AXES; ++i)
    {
        // 입력이 계속 initial일 때의 지연값으로 채워, 출력이 바로 initial이 되게 한다.
        delay1[i] = *axes[i] / (1.0f + a1 + a2);
        delay2[i] = delay1[i];
    }
}

void KImuFilter_Apply(KImuData *data)
{
    float *axes[K_IMU_FILTER_AXES];
    KImuFilter_GetAxes(data, axes);
    for (int i = 0; i < K_IMU_FILTER_AXES; ++i)
    {
        const float d0 = *axes[i] - a1 * delay1[i] - a2 * delay2[i];
        *axes[i] = b0 * d0 + b1 * delay1[i] + b2 * delay2[i];
        delay2[i] = delay1[i];
        delay1[i] = d0;
    }
}
