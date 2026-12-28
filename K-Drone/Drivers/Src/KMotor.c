#include "KMotor.h"

#include "FreeRTOS.h"
#include "KDShot.h"
#include "KDefine.h"
#include "KLogger.h"
#include "KUsb.h"
#include "semphr.h"
#include "task.h"

typedef enum
{
    MOTOR_IDLE,
    MOTOR_READY,
    MOTOR_RUNNING,
    MOTOR_STOPPING // KMotor_Update가 정지 프레임을 보내는 중
} MotorState;

typedef struct
{
    TickType_t start;
    TickType_t duration;
    bool pending;
} KMotorTimer;

static StaticSemaphore_t motorMutexBuffer;
static SemaphoreHandle_t motorMutex;
static MotorState state;
static TickType_t readyStart;
static TickType_t stopStart;
static TickType_t lastFrame;
static KMotorTimer timers[K_MOTOR_COUNT];
static bool frameChanged;
static bool continuous;
static TickType_t lastCommand;
static uint16_t requested[K_MOTOR_COUNT];
static const uint16_t stopped[K_MOTOR_COUNT] = {0};

static bool KMotor_Lock(void)
{
    const bool acquired = motorMutex != NULL && xSemaphoreTake(motorMutex, portMAX_DELAY) == pdTRUE;
    return acquired;
}

/* FlightTask용 함수는 뮤텍스를 기다리지 않는다. CLI가 잡고 있으면 BUSY를 돌려주고 다음 주기에 다시 부른다. */
static bool KMotor_TryLock(void)
{
    const bool acquired = motorMutex != NULL && xSemaphoreTake(motorMutex, 0) == pdTRUE;
    return acquired;
}

static void KMotor_Disable(void)
{
    KDShot_Disable();
    memset(requested, 0, sizeof(requested));
    frameChanged = false;
    continuous = false;
    state = MOTOR_IDLE;
}

static bool KMotor_LinkExpired(const TickType_t now)
{
    const bool expired = continuous && now - lastCommand >= pdMS_TO_TICKS(K_MOTOR_LINK_TIMEOUT_MS);
    return expired;
}

static bool KMotor_HasOutput(void)
{
    const bool hasOutput = memcmp(requested, stopped, sizeof(requested)) != 0;
    return hasOutput;
}

static bool KMotor_StopAllLocked(void)
{
    if (state == MOTOR_IDLE)
    {
        return true;
    }

    KDShot_BuildFrame(stopped);
    const TickType_t start = xTaskGetTickCount();
    do
    {
        if (!KDShot_SendFrame())
        {
            KMotor_Disable();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(K_MOTOR_FRAME_MS));
    } while (xTaskGetTickCount() - start < pdMS_TO_TICKS(K_MOTOR_STOP_MS));
    KMotor_Disable();
    return true;
}

/* KMotor_Update(비행 태스크)에서 쓰는 정지. 기다리지 않고 정지 상태로 바꾼 뒤 주기마다 정지 프레임을 보낸다. */
static void KMotor_BeginStopLocked(void)
{
    if (state == MOTOR_IDLE || state == MOTOR_STOPPING)
    {
        return;
    }
    memset(requested, 0, sizeof(requested));
    frameChanged = false;
    continuous = false;
    KDShot_BuildFrame(stopped);
    state = MOTOR_STOPPING;
    stopStart = xTaskGetTickCount();
    lastFrame = stopStart - pdMS_TO_TICKS(K_MOTOR_FRAME_MS);
}

static bool KMotor_Apply(const KMotorId first, const uint16_t *const outputs, const uint8_t count,
                         const uint32_t durationMs)
{
    if (state == MOTOR_STOPPING || (unsigned)first >= K_MOTOR_COUNT || count > K_MOTOR_COUNT - first || continuous ||
        outputs == NULL || durationMs == 0U || durationMs > K_MOTOR_MAX_MS)
    {
        (void)KMotor_StopAllLocked();
        return false;
    }
    const TickType_t now = xTaskGetTickCount();
    for (uint8_t i = 0; i < count; ++i)
    {
        const uint16_t throttle = outputs[i];
        if (throttle != 0U && (throttle < K_MOTOR_MIN_THROTTLE || throttle > K_MOTOR_MAX_THROTTLE))
        {
            (void)KMotor_StopAllLocked();
            return false;
        }
    }
    for (uint8_t i = 0; i < count; ++i)
    {
        requested[first + i] = outputs[i];
        timers[first + i].pending = true;
        timers[first + i].duration = pdMS_TO_TICKS(durationMs);
    }
    if (!KMotor_HasOutput())
    {
        const bool success = KMotor_StopAllLocked();
        return success;
    }
    if (state == MOTOR_IDLE)
    {
        if (!KDShot_Enable())
        {
            KMotor_Disable();
            return false;
        }
        KDShot_BuildFrame(stopped);
        state = MOTOR_READY;
        readyStart = now;
        lastFrame = now - pdMS_TO_TICKS(K_MOTOR_FRAME_MS);
    }
    frameChanged = true;
    return true;
}

static void KMotor_UpdateLocked(void)
{
    if (state == MOTOR_IDLE)
    {
        return;
    }
    const TickType_t now = xTaskGetTickCount();
    if (state == MOTOR_STOPPING)
    {
        if (now - stopStart >= pdMS_TO_TICKS(K_MOTOR_STOP_MS))
        {
            KMotor_Disable();
        }
        else if (now - lastFrame >= pdMS_TO_TICKS(K_MOTOR_FRAME_MS))
        {
            lastFrame = now;
            if (!KDShot_SendFrame())
            {
                KMotor_Disable();
            }
        }
        return;
    }
#if K_DEBUG
    if (!KUsb_IsOpen())
    {
        KMotor_BeginStopLocked();
        return;
    }
#endif
    /* 비행 태스크가 오래 멈췄다면 이전 명령으로 모터를 다시 구동하지 않는다. */
    if (now - lastFrame > pdMS_TO_TICKS(K_MOTOR_MAX_GAP_MS))
    {
        KMotor_BeginStopLocked();
        KLOG_ERROR("DShot update timeout");
        return;
    }
    if (KMotor_LinkExpired(now))
    {
        KMotor_BeginStopLocked();
        KLOG_ERROR("DShot link timeout");
        return;
    }
    if (state == MOTOR_RUNNING && !continuous)
    {
        for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
        {
            if (requested[i] != 0U && !timers[i].pending && now - timers[i].start >= timers[i].duration)
            {
                requested[i] = 0U;
                frameChanged = true;
            }
        }
        if (!KMotor_HasOutput())
        {
            KMotor_BeginStopLocked();
            KLOG_INFO("DShot300 transmission complete");
            return;
        }
    }
    if (now - lastFrame < pdMS_TO_TICKS(K_MOTOR_FRAME_MS))
    {
        return;
    }
    if (state == MOTOR_READY && now - readyStart >= pdMS_TO_TICKS(K_MOTOR_READY_MS))
    {
        state = MOTOR_RUNNING;
    }
    if (state == MOTOR_RUNNING && frameChanged)
    {
        /* 짧은 명령도 첫 출력 프레임부터 시간을 센다. 다른 모터의 타이머는 유지한다. */
        for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
        {
            if (timers[i].pending)
            {
                timers[i].start = now;
                timers[i].pending = false;
            }
        }
        KDShot_BuildFrame(requested);
        frameChanged = false;
    }
    lastFrame = now;
    if (!KDShot_SendFrame())
    {
        KMotor_Disable();
    }
}

bool KMotor_SetOutputs(const uint16_t outputs[K_MOTOR_COUNT], const uint32_t durationMs)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    const bool success = KMotor_Apply(K_MOTOR_1, outputs, K_MOTOR_COUNT, durationMs);
    xSemaphoreGive(motorMutex);
    return success;
}

bool KMotor_Run(const KMotorId motor, const uint16_t throttle, const uint32_t durationMs)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    const bool success = KMotor_Apply(motor, &throttle, 1U, durationMs);
    xSemaphoreGive(motorMutex);
    return success;
}

bool KMotor_SetSpeed(const KMotorId motor, const uint16_t throttle)
{
    const bool success = KMotor_Run(motor, throttle, K_MOTOR_DEFAULT_MS);
    return success;
}

bool KMotor_GetSpeed(const KMotorId motor, uint16_t *const throttle)
{
    if ((unsigned)motor >= K_MOTOR_COUNT || throttle == NULL || !KMotor_Lock())
    {
        return false;
    }
    *throttle = requested[motor];
    xSemaphoreGive(motorMutex);
    return true;
}

bool KMotor_Stop(const KMotorId motor)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    if ((unsigned)motor >= K_MOTOR_COUNT)
    {
        (void)KMotor_StopAllLocked();
        xSemaphoreGive(motorMutex);
        return false;
    }

    requested[motor] = 0U;
    frameChanged = true;
    bool success = true;
    if (!KMotor_HasOutput())
    {
        success = KMotor_StopAllLocked();
    }
    xSemaphoreGive(motorMutex);
    return success;
}

bool KMotor_StopAll(void)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    const bool success = KMotor_StopAllLocked();
    xSemaphoreGive(motorMutex);
    return success;
}

/* 정지 상태에서만 연속 모드를 시작한다. 실패해도 정지하지 않으므로 정지는 부르는 쪽이 정한다. */
static bool KMotor_ArmLocked(void)
{
    static const uint16_t idle[K_MOTOR_COUNT] = {
        K_MOTOR_IDLE_THROTTLE, K_MOTOR_IDLE_THROTTLE, K_MOTOR_IDLE_THROTTLE, K_MOTOR_IDLE_THROTTLE
    };
    // 정지 상태에서 상수 아이들 값으로 부르므로 KMotor_Apply가 블로킹 정지를 하는 경로는 타지 않는다.
    if (state != MOTOR_IDLE || !KMotor_Apply(K_MOTOR_1, idle, K_MOTOR_COUNT, K_MOTOR_LINK_TIMEOUT_MS))
    {
        return false;
    }
    lastCommand = xTaskGetTickCount();
    continuous = true;
    return true;
}

/* 연속 모드의 M1~M4 값을 검사하고 갱신한다. 실패해도 정지하지 않으므로 정지는 부르는 쪽이 정한다. */
static bool KMotor_DriveLocked(const uint16_t outputs[K_MOTOR_COUNT], bool *const running)
{
    const TickType_t now = xTaskGetTickCount();
    /* 늦게 도착한 갱신 명령으로 만료된 시동을 되살리지 않는다. */
    if (!continuous || KMotor_LinkExpired(now) || running == NULL || outputs == NULL)
    {
        return false;
    }
    for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
    {
        const uint16_t throttle = outputs[i];
        if (throttle < K_MOTOR_IDLE_THROTTLE || throttle > K_MOTOR_MAX_THROTTLE ||
            (state == MOTOR_READY && throttle != K_MOTOR_IDLE_THROTTLE))
        {
            return false;
        }
    }
    lastCommand = now;
    *running = state == MOTOR_RUNNING;
    if (*running)
    {
        for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
        {
            /* 연속 시험에서 개별 정지한 모터는 다음 갱신에도 정지 상태를 유지한다. */
            if (requested[i] != 0U && requested[i] != outputs[i])
            {
                requested[i] = outputs[i];
                frameChanged = true;
            }
        }
    }
    return true;
}

bool KMotor_Arm(void)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    const bool success = KMotor_ArmLocked();
    if (!success)
    {
        (void)KMotor_StopAllLocked();
    }
    xSemaphoreGive(motorMutex);
    return success;
}

bool KMotor_Drive(const uint16_t throttle, bool *const running)
{
    const uint16_t outputs[K_MOTOR_COUNT] = {throttle, throttle, throttle, throttle};
    const bool success = KMotor_DriveOutputs(outputs, running);
    return success;
}

bool KMotor_DriveOutputs(const uint16_t outputs[K_MOTOR_COUNT], bool *const running)
{
    if (!KMotor_Lock())
    {
        return false;
    }
    const bool success = KMotor_DriveLocked(outputs, running);
    if (!success)
    {
        (void)KMotor_StopAllLocked();
    }
    xSemaphoreGive(motorMutex);
    return success;
}

KMotorTryResult KMotor_TryArm(void)
{
    if (!KMotor_TryLock())
    {
        return K_MOTOR_TRY_BUSY;
    }
    // 실패는 CLI 시험이 모터를 쓰는 중이라는 뜻이므로 그 시험은 멈추지 않는다.
    const bool success = KMotor_ArmLocked();
    xSemaphoreGive(motorMutex);
    return success ? K_MOTOR_TRY_OK : K_MOTOR_TRY_REJECTED;
}

KMotorTryResult KMotor_TryDriveOutputs(const uint16_t outputs[K_MOTOR_COUNT], bool *const running)
{
    if (!KMotor_TryLock())
    {
        return K_MOTOR_TRY_BUSY;
    }
    const bool success = KMotor_DriveLocked(outputs, running);
    if (!success)
    {
        KMotor_BeginStopLocked();
    }
    xSemaphoreGive(motorMutex);
    return success ? K_MOTOR_TRY_OK : K_MOTOR_TRY_REJECTED;
}

bool KMotor_RequestStop(void)
{
    if (!KMotor_TryLock())
    {
        return false;
    }
    KMotor_BeginStopLocked();
    xSemaphoreGive(motorMutex);
    return true;
}

void KMotor_Init(void)
{
    // 생성 전에는 구동 명령을 거부한다.
    motorMutex = xSemaphoreCreateMutexStatic(&motorMutexBuffer);
    configASSERT(motorMutex != NULL);
}

void KMotor_Update(void)
{
    /* 비행 태스크는 기다리지 않는다. CLI가 뮤텍스를 잡고 있으면(블로킹 정지 중 최대 K_MOTOR_STOP_MS) 이번 주기를 건너뛴다. */
    if (!KMotor_TryLock())
    {
        return;
    }
    KMotor_UpdateLocked();
    xSemaphoreGive(motorMutex);
}
