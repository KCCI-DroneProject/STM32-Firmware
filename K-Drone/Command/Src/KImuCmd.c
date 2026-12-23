#include "KImuCmd.h"

#include <math.h>
#include "KImu.h"
#include "KUsb.h"
#include "cmsis_os2.h"

/* 출력은 정수만 쓴다. (nano.specs printf는 float을 지원하지 않는다) */
#define K_IMU_CMD_MILLI          1000.0f
#define K_IMU_CMD_AXIS_COUNT     6
#define K_IMU_CMD_STAT_WINDOW_MS 3000U
#define K_IMU_CMD_STAT_PERIOD_MS 1U
#define K_IMU_CMD_MS_PER_SECOND  1000U

static const char *const NAMES[K_IMU_COUNT] = {"BMI088", "BMI270"};

/* 평균과 분산을 한 번에 구한다. (Welford 방식: 합의 제곱을 쓰면 float에서 중력 9.8에 묻혀 작은 분산이 사라진다) */
typedef struct
{
    uint16_t count;
    uint16_t failCount;
    float mean[K_IMU_CMD_AXIS_COUNT];
    float m2[K_IMU_CMD_AXIS_COUNT];
} KImuCmdStat;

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

static bool KImuCmd_Read(const char *args)
{
    (void)args;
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
    return true;
}

static void KImuCmd_PrintStats(const KImuCmdStat *stats)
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

/* 키를 받거나 터미널이 닫히면 멈춘다. 받은 키는 명령 입력으로 넘기지 않고 버린다.
   명령을 입력한 Enter가 \r\n으로 오면 \n이 남아 있으므로 줄바꿈 문자는 무시한다. */
static bool KImuCmd_IsStopRequested(void)
{
    uint8_t c;
    while (KUsb_Read(&c))
    {
        if (c != '\r' && c != '\n')
        {
            return true;
        }
    }
    return !KUsb_IsOpen();
}

/* 두 IMU를 번갈아 읽어 3초마다 평균과 표준편차를 출력한다.
   멈출 때까지 CLI와 로그 출력이 멈춘다. (로그는 버퍼에 쌓였다가 멈춘 뒤 나온다) */
static bool KImuCmd_Stat(const char *args)
{
    (void)args;
    const uint32_t windowTicks = K_IMU_CMD_STAT_WINDOW_MS * osKernelGetTickFreq() / K_IMU_CMD_MS_PER_SECOND;
    KCmd_Printf("imu stat every 3s, press any key to stop\r\n");

    while (true)
    {
        KImuCmdStat stats[K_IMU_COUNT] = {0};
        const uint32_t startTick = osKernelGetTickCount();

        while (osKernelGetTickCount() - startTick < windowTicks)
        {
            if (KImuCmd_IsStopRequested())
            {
                KCmd_Printf("imu stat stop\r\n");
                return true;
            }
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
            osDelay(K_IMU_CMD_STAT_PERIOD_MS);
        }
        KImuCmd_PrintStats(stats);
    }
}

KCmdGroup KImuCmd_Get(void)
{
    static const KCmd commands[] = {
        {"read", "", "print accel(mm/s^2), gyro(mrad/s) in body frame", KImuCmd_Read, NULL},
        {"stat", "", "mean and std every 3s until a key is pressed", KImuCmd_Stat, NULL},
    };
    return (KCmdGroup){
        .name = "imu",
        .desc = "IMU sensors (BMI088, BMI270)",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
