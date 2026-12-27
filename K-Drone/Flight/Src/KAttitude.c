#include "KAttitude.h"

#include <math.h>

/* 가속도 보정 세기. 클수록 가속도를 빨리 따라가고(약 1/Kp초에 수렴) 진동에 흔들린다. */
#define K_ATT_KP 0.5f
/* 자이로 오프셋이 천천히 변하는 것을 따라간다. yaw 오프셋은 가속도로 알 수 없어 보정되지 않는다. */
#define K_ATT_KI 0.01f
/* 가속도 크기가 중력의 이 범위를 벗어나면 기체가 가속 중이라 보고 기울기 보정을 하지 않는다. */
#define K_ATT_ACC_MIN_G 0.8f
#define K_ATT_ACC_MAX_G 1.2f
#define K_ATT_GRAVITY_MSS 9.80665f

// TODO: 상태를 보호하지 않는다, Update와 GetEuler를 다른 태스크에서 부르게 되면 임계 구역을 추가
/* 기체 좌표를 NED(북, 동, 아래) 좌표로 돌리는 쿼터니언 */
static float q0 = 1.0f;
static float q1 = 0.0f;
static float q2 = 0.0f;
static float q3 = 0.0f;
static float gyroBias[3];
static float integral[3];

static void KAttitude_Normalize(void)
{
    const float norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm <= 0.0f)
    {
        q0 = 1.0f;
        q1 = q2 = q3 = 0.0f;
        return;
    }
    q0 /= norm;
    q1 /= norm;
    q2 /= norm;
    q3 /= norm;
}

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
    q0 = cr * cp;
    q1 = sr * cp;
    q2 = cr * sp;
    q3 = -sr * sp;
    KAttitude_Normalize();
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
        const float vx = 2.0f * (q1 * q3 - q0 * q2);
        const float vy = 2.0f * (q0 * q1 + q2 * q3);
        const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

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
    const float a = q0;
    const float b = q1;
    const float c = q2;
    q0 += (-b * gx - c * gy - q3 * gz) * halfDt;
    q1 += (a * gx + c * gz - q3 * gy) * halfDt;
    q2 += (a * gy - b * gz + q3 * gx) * halfDt;
    q3 += (a * gz + b * gy - c * gx) * halfDt;
    KAttitude_Normalize();
}

void KAttitude_GetEuler(KAttitudeEuler *euler)
{
    euler->roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    // 계산 오차로 1을 살짝 넘으면 asinf가 NaN이 되므로 자른다.
    const float sinPitch = fmaxf(-1.0f, fminf(1.0f, 2.0f * (q0 * q2 - q3 * q1)));
    euler->pitch = asinf(sinPitch);
    euler->yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}
