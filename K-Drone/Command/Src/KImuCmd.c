#include "KCmd.h"

#include <math.h>
#include "KImu.h"
#include "main.h"

/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) */
#define K_IMU_CMD_MILLI        1000.0f
#define K_IMU_CMD_AXIS_COUNT   6
#define K_IMU_STREAM_PERIOD_MS 100
#define K_IMU_STAT_PERIOD_MS   1
#define K_IMU_STAT_WINDOW_MS   3000U

/* 평균과 분산을 한 번에 구한다. (Welford 방식: 합의 제곱을 쓰면 float에서 중력 9.8에 묻혀 작은 분산이 사라진다) */
typedef struct
{
    uint16_t count;
    uint16_t failCount;
    float mean[K_IMU_CMD_AXIS_COUNT];
    float m2[K_IMU_CMD_AXIS_COUNT];
} KImuCmdStat;

static const char *const NAMES[K_IMU_COUNT] = {"BMI088", "BMI270"};

/* imu stat 반복 출력 상태. KCmd 반복 함수(KApp 태스크)에서만 쓴다. */
static KImuCmdStat stats[K_IMU_COUNT];
static uint32_t statStartTick;

static void KImuCmd_ToArray(const KImuData *data, float *values)
{
    values[0] = data->accX;
    values[1] = data->accY;
    values[2] = data->accZ;
    values[3] = data->gyroX;
    values[4] = data->gyroY;
    values[5] = data->gyroZ;
}

static void KImuCmd_PrintMilli(const char *name, const char *label, const float *values)
{
    KCmd_Printf("%s,%s,%d,%d,%d,%d,%d,%d\r\n", name, label, (int)(values[0] * K_IMU_CMD_MILLI),
                (int)(values[1] * K_IMU_CMD_MILLI), (int)(values[2] * K_IMU_CMD_MILLI),
                (int)(values[3] * K_IMU_CMD_MILLI), (int)(values[4] * K_IMU_CMD_MILLI),
                (int)(values[5] * K_IMU_CMD_MILLI));
}

static void KImuCmd_AddSample(KImuCmdStat *stat, const KImuData *data)
{
    float values[K_IMU_CMD_AXIS_COUNT];
    KImuCmd_ToArray(data, values);

    stat->count++;
    for (uint8_t axis = 0; axis < K_IMU_CMD_AXIS_COUNT; axis++)
    {
        const float delta = values[axis] - stat->mean[axis];
        stat->mean[axis] += delta / (float)stat->count;
        stat->m2[axis] += delta * (values[axis] - stat->mean[axis]);
    }
}

static void KImuCmd_ResetStats(void)
{
    memset(stats, 0, sizeof(stats));
    statStartTick = HAL_GetTick();
}

static void KImuCmd_PrintStats(void)
{
    for (uint8_t id = 0; id < K_IMU_COUNT; id++)
    {
        const KImuCmdStat *const stat = &stats[id];
        KCmd_Printf("%s,n=%u,fail=%u\r\n", NAMES[id], stat->count, stat->failCount);
        if (stat->count < 2)
        {
            continue;
        }
        float std[K_IMU_CMD_AXIS_COUNT];
        for (uint8_t axis = 0; axis < K_IMU_CMD_AXIS_COUNT; axis++)
        {
            std[axis] = sqrtf(stat->m2[axis] / (float)(stat->count - 1));
        }
        KImuCmd_PrintMilli(NAMES[id], "mean", stat->mean);
        KImuCmd_PrintMilli(NAMES[id], "std", std);
    }
}

/* 두 IMU의 현재 값을 한 줄씩 출력한다. (imu read, imu stream) */
static void KImuCmd_PrintNow(void)
{
    for (uint8_t id = 0; id < K_IMU_COUNT; id++)
    {
        KImuData data;
        if (!KImu_Read((KImuId)id, &data))
        {
            KCmd_Printf("%s read fail\r\n", NAMES[id]);
            continue;
        }
        float values[K_IMU_CMD_AXIS_COUNT];
        KImuCmd_ToArray(&data, values);
        KImuCmd_PrintMilli(NAMES[id], "now", values);
    }
}

/* 1ms마다 두 IMU를 읽어 모으고 3초마다 평균과 표준편차를 출력한다.
   KApp 루프가 출력 때문에 밀리면 그만큼 샘플이 줄어든다. (n으로 확인) */
static void KImuCmd_StatUpdate(void)
{
    for (uint8_t id = 0; id < K_IMU_COUNT; id++)
    {
        KImuData data;
        if (KImu_Read((KImuId)id, &data))
        {
            KImuCmd_AddSample(&stats[id], &data);
        }
        else
        {
            stats[id].failCount++;
        }
    }
    if (HAL_GetTick() - statStartTick >= K_IMU_STAT_WINDOW_MS)
    {
        KImuCmd_PrintStats();
        KImuCmd_ResetStats();
    }
}

K_COMMAND_GROUP(imu, "IMU sensors (BMI088, BMI270)")

K_RELEASE_COMMAND(imu, read, "", "print accel(mm/s^2), gyro(mrad/s) in body frame")
{
    KImuCmd_PrintNow();
    return true;
}

K_RELEASE_COMMAND(imu, stream, "", "start or stop printing every 100ms")
{
    KCmd_ToggleRepeat(KImuCmd_PrintNow, K_IMU_STREAM_PERIOD_MS);
    return true;
}

K_RELEASE_COMMAND(imu, stat, "", "start or stop mean and std every 3s")
{
    // 켜든 끄든 이전 값이 남지 않게 비운다.
    KImuCmd_ResetStats();
    KCmd_ToggleRepeat(KImuCmd_StatUpdate, K_IMU_STAT_PERIOD_MS);
    return true;
}
