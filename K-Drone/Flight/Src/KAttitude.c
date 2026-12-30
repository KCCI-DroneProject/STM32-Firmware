#include "KAttitude.h"

#include <math.h>
#include "KLevelTrim.h"

/* 가속도 보정 세기. 클수록 가속도를 빨리 따라가고(약 1/Kp초에 수렴) 진동에 흔들린다. */
#define K_ATT_KP 0.5f
/* 자이로 오프셋이 천천히 변하는 것을 따라간다. yaw 오프셋은 가속도로 알 수 없어 보정되지 않는다. */
#define K_ATT_KI 0.01f
/* 가속도 크기가 중력의 이 범위를 벗어나면 기체가 가속 중이라 보고 기울기 보정을 하지 않는다. */
#define K_ATT_ACC_MIN_G 0.8f
#define K_ATT_ACC_MAX_G 1.2f
#define K_ATT_GRAVITY_MSS 9.80665f

// TODO: 상태를 보호하지 않는다, Update와 GetQuat를 다른 태스크에서 부르게 되면 임계 구역을 추가
/* 보드 좌표를 NED(북, 동, 아래) 좌표로 돌리는 쿼터니언 */
static KQuat q = {.w = 1.0f};
/* 정지 보정 때 잡은 자이로 오프셋 */
static float gyroBias[3];
static float integral[3];
/* 수평 보정: 기체 좌표를 보드 좌표로 돌리는 쿼터니언. 보드가 프레임에 살짝 기울어 붙은 만큼이다. */
static KQuat trim = {
    .w = K_LEVEL_TRIM_W,
    .x = K_LEVEL_TRIM_X,
    .y = K_LEVEL_TRIM_Y,
    .z = K_LEVEL_TRIM_Z,
};

void KAttitude_Reset(const KImuData *stillAverage)
{
    gyroBias[0] = stillAverage->gyroX;
    gyroBias[1] = stillAverage->gyroY;
    gyroBias[2] = stillAverage->gyroZ;
    integral[0] = integral[1] = integral[2] = 0.0f;

    // 정지해 있으면 가속도 센서는 중력을 받치는 힘(위쪽)을 잰다. 수평이면 (0, 0, -g)다.
    const float roll = atan2f(-stillAverage->accY, -stillAverage->accZ);
    const float pitch = atan2f(stillAverage->accX, sqrtf(stillAverage->accY * stillAverage->accY +
                                                         stillAverage->accZ * stillAverage->accZ));
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    const KQuat initial = {.w = cr * cp, .x = sr * cp, .y = cr * sp, .z = -sr * sp};
    q = KMath_QuatNormalize(&initial);
}

void KAttitude_Update(const KImuData *imu, const float dt)
{
    float gx = imu->gyroX - gyroBias[0];
    float gy = imu->gyroY - gyroBias[1];
    float gz = imu->gyroZ - gyroBias[2];

    // 측정한 가속도의 부호를 바꿔 중력 방향(아래)으로 만든다.
    float ax = -imu->accX;
    float ay = -imu->accY;
    float az = -imu->accZ;
    const float accNorm = sqrtf(ax * ax + ay * ay + az * az);
    if (accNorm > K_ATT_ACC_MIN_G * K_ATT_GRAVITY_MSS && accNorm < K_ATT_ACC_MAX_G * K_ATT_GRAVITY_MSS)
    {
        ax /= accNorm;
        ay /= accNorm;
        az /= accNorm;

        // 현재 자세에서 예상되는 중력 방향 (NED의 아래 축을 기체 좌표로 나타낸 것)
        const float vx = 2.0f * (q.x * q.z - q.w * q.y);
        const float vy = 2.0f * (q.w * q.x + q.y * q.z);
        const float vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;

        // 측정한 방향과 예상한 방향의 외적: 예상을 측정 쪽으로 돌리는 회전축과 크기
        const float ex = ay * vz - az * vy;
        const float ey = az * vx - ax * vz;
        const float ez = ax * vy - ay * vx;

        integral[0] += K_ATT_KI * ex * dt;
        integral[1] += K_ATT_KI * ey * dt;
        integral[2] += K_ATT_KI * ez * dt;
        gx += K_ATT_KP * ex + integral[0];
        gy += K_ATT_KP * ey + integral[1];
        gz += K_ATT_KP * ez + integral[2];
    }

    // 쿼터니언 미분: dq/dt = 0.5 * q ⊗ (0, gx, gy, gz)
    const float halfDt = 0.5f * dt;
    const KQuat next = {
        .w = q.w + (-q.x * gx - q.y * gy - q.z * gz) * halfDt,
        .x = q.x + (q.w * gx + q.y * gz - q.z * gy) * halfDt,
        .y = q.y + (q.w * gy - q.x * gz + q.z * gx) * halfDt,
        .z = q.z + (q.w * gz + q.x * gy - q.y * gx) * halfDt,
    };
    q = KMath_QuatNormalize(&next);
}

void KAttitude_GetQuat(KQuat *quat)
{
    // 기체→NED = 보드→NED ⊗ 기체→보드
    *quat = KMath_QuatMultiply(&q, &trim);
}

void KAttitude_SetTrim(const KQuat *newTrim)
{
    trim = KMath_QuatNormalize(newTrim);
}

void KAttitude_GetRate(const KImuData *imu, float rate[3])
{
    rate[0] = imu->gyroX - gyroBias[0];
    rate[1] = imu->gyroY - gyroBias[1];
    rate[2] = imu->gyroZ - gyroBias[2];
    // 보드→기체는 trim의 켤레 회전이다.
    const KQuat boardToVehicle = KMath_QuatConjugate(&trim);
    KMath_QuatRotate(&boardToVehicle, rate);
}
