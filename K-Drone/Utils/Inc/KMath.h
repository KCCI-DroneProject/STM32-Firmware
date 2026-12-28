#pragma once

#include <math.h>

/* 여러 모듈이 쓰는 짧은 계산. 상태가 없고 짧아 static inline으로 둔다. (Release에서 호출한 자리에 들어간다) */

#define K_MATH_RAD_TO_DEG 57.29578f
/* 회전 벡터로 바꿀 때 벡터 부분이 이보다 작으면 각도/길이 비를 작은 각 극한값 2로 둔다. (0으로 나누기 방지) */
#define K_MATH_MIN_ROTATION_NORM 1.0e-6f

/* 해밀턴 쿼터니언 (w, x, y, z). a ⊗ b는 b 회전 뒤에 a 회전을 한 것이다. q와 -q는 같은 회전이다. */
typedef struct
{
    float w;
    float x;
    float y;
    float z;
} KQuat;

static inline float KMath_Clamp(const float value, const float min, const float max)
{
    return fminf(fmaxf(value, min), max);
}

static inline KQuat KMath_QuatMultiply(const KQuat *a, const KQuat *b)
{
    return (KQuat){
        .w = a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z,
        .x = a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y,
        .y = a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x,
        .z = a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w,
    };
}

/* 반대 회전. 단위 쿼터니언에서는 역원과 같다. */
static inline KQuat KMath_QuatConjugate(const KQuat *q)
{
    return (KQuat){.w = q->w, .x = -q->x, .y = -q->y, .z = -q->z};
}

/* 길이가 0이면 방향을 알 수 없으므로 회전 없음(1, 0, 0, 0)을 돌려준다. */
static inline KQuat KMath_QuatNormalize(const KQuat *q)
{
    const float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (norm <= 0.0f)
    {
        return (KQuat){.w = 1.0f};
    }
    // 나눗셈(Cortex-M7에서 약 14사이클)을 한 번만 하고 나머지는 곱셈으로 한다.
    const float inverse = 1.0f / norm;
    return (KQuat){.w = q->w * inverse, .x = q->x * inverse, .y = q->y * inverse, .z = q->z * inverse};
}

/* 벡터를 단위 쿼터니언 q로 돌린다: q ⊗ v ⊗ q*.
   v' = v + w·t + u × t, t = 2(u × v), u는 q의 벡터 부분 (쿼터니언 곱 두 번보다 계산이 적다) */
static inline void KMath_QuatRotate(const KQuat *q, float vector[3])
{
    const float tx = 2.0f * (q->y * vector[2] - q->z * vector[1]);
    const float ty = 2.0f * (q->z * vector[0] - q->x * vector[2]);
    const float tz = 2.0f * (q->x * vector[1] - q->y * vector[0]);
    vector[0] += q->w * tx + q->y * tz - q->z * ty;
    vector[1] += q->w * ty + q->z * tx - q->x * tz;
    vector[2] += q->w * tz + q->x * ty - q->y * tx;
}

/* 단위 쿼터니언을 회전 벡터(축 × 각도, rad)로 바꾼다. 짧은 쪽(180° 이하)으로 돈다. */
static inline void KMath_QuatToRotationVector(const KQuat *q, float rotation[3])
{
    // w가 음수면 반대로 크게 도는 쪽이므로 -q(같은 회전)로 뒤집는다.
    const float sign = q->w < 0.0f ? -1.0f : 1.0f;
    const float norm = sqrtf(q->x * q->x + q->y * q->y + q->z * q->z);
    const float scale = norm > K_MATH_MIN_ROTATION_NORM ? 2.0f * atan2f(norm, sign * q->w) / norm : 2.0f;
    rotation[0] = sign * scale * q->x;
    rotation[1] = sign * scale * q->y;
    rotation[2] = sign * scale * q->z;
}
