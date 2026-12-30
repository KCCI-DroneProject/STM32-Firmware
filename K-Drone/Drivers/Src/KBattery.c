#include "KBattery.h"

#include <math.h>
#include "FreeRTOS.h"
#include "KDefine.h"
#include "KLogger.h"
#include "KMath.h"
#include "adc.h"
#include "task.h"

#define K_BATTERY_PERIOD_MS      100U
#define K_BATTERY_ADC_TIMEOUT_MS 2U
#define K_BATTERY_ADC_MAX        65535.0f
#define K_BATTERY_VREF_MV        3300.0f
/* 분압 배율. ArduPilot MicoAir743v2 hwdef 값이다. */
#define K_BATTERY_VOLTAGE_SCALE  21.12f
/* 전류 센서 배율(A/V = mA/mV). MicoAir AM32-4IN1-55A 사양 12.75mV/A의 역수다. (ArduPilot 보드 기본값은 40.2)
   TODO: 실제 전류로 확인하지 않았다, 충전량(mAh)과 usedMah를 비교해 보정한다. */
#define K_BATTERY_CURRENT_SCALE  78.4f
/* 저역통과 시정수. 스로틀을 올릴 때 잠깐 떨어지는 전압을 거른다. */
#define K_BATTERY_FILTER_MS      1000.0f
#define K_BATTERY_FILTER_GAIN    (K_BATTERY_PERIOD_MS / (K_BATTERY_FILTER_MS + K_BATTERY_PERIOD_MS))

/* 셀당 이 전압보다 낮으면 배터리가 연결되지 않은 것으로 본다. */
#define K_BATTERY_DETECT_CELL_MV   2500U
#define K_BATTERY_LOW_CELL_MV      3500U
#define K_BATTERY_CRITICAL_CELL_MV 3300U
/* 저전압이 이 시간 동안 이어져야 경고한다. */
#define K_BATTERY_LOW_DELAY_MS     10000U

/* 전류가 이보다 크면 시동 상태가 아니어도 부하가 있는 것으로 본다. (CLI 모터 시험) */
#define K_BATTERY_LOAD_MA          2000U
/* 부하가 사라진 뒤 전압이 회복될 때까지 기다리는 시간 (ArduPilot BattEstimate.lua) */
#define K_BATTERY_REST_MS          10000U
#define K_BATTERY_PERCENT          100.0f
#define K_BATTERY_MS_PER_HOUR      3600000.0f

/* 경고 LED를 켜고 끄는 간격 */
#define K_BATTERY_LOW_BLINK_MS      500U
#define K_BATTERY_CRITICAL_BLINK_MS 100U

/* 100ms 평균을 내려고 모으는 ADC 값. AppTask에서만 쓴다. */
typedef struct
{
    uint32_t voltageSum;
    uint32_t currentSum;
    uint32_t count;
    bool failed;
} KBatterySamples;

static KBatterySamples samples;
/* AppTask만 쓰고, 다른 태스크는 KBattery_GetStatus로 읽는다. 임계 구역으로 보호한다. */
static KBatteryStatus sharedStatus;

/* 한 번 실패하면 타임아웃을 되풀이하지 않게 이번 평균이 끝날 때까지 읽지 않는다.
   rank 1(PC0 전압), rank 2(PC1 전류)를 차례로 읽는다.
   Low Power Auto Wait가 켜져 있어 값을 읽을 때까지 다음 변환이 기다리므로, 중간에 선점돼도 두 값이 섞이지 않는다. */
static void KBattery_TakeSample(void)
{
    if (samples.failed)
    {
        return;
    }
    uint32_t raw[2];
    bool success = HAL_ADC_Start(&hadc1) == HAL_OK;
    for (uint8_t i = 0; success && i < 2; ++i)
    {
        success = HAL_ADC_PollForConversion(&hadc1, K_BATTERY_ADC_TIMEOUT_MS) == HAL_OK;
        if (success)
        {
            raw[i] = HAL_ADC_GetValue(&hadc1);
        }
    }
    (void)HAL_ADC_Stop(&hadc1);
    if (!success)
    {
        samples.failed = true;
        return;
    }
    samples.voltageSum += raw[0];
    samples.currentSum += raw[1];
    samples.count++;
}

/* 모은 값의 평균으로 전압과 전류를 갱신하고 다시 모으기 시작한다. 읽기에 실패했으면 false. */
static bool KBattery_UpdateMeasurement(KBatteryStatus *status)
{
    static bool filterReady;
    static float packMv;

    const KBatterySamples taken = samples;
    samples = (KBatterySamples){0};
    if (taken.failed)
    {
        filterReady = false;
        status->failCount++;
        return false;
    }

    const float sumToMv = K_BATTERY_VREF_MV / (K_BATTERY_ADC_MAX * (float)taken.count);
    const float sampleMv = (float)taken.voltageSum * sumToMv * K_BATTERY_VOLTAGE_SCALE;
    const float currentPinMv = (float)taken.currentSum * sumToMv;
    packMv = filterReady ? packMv + K_BATTERY_FILTER_GAIN * (sampleMv - packMv) : sampleMv;
    filterReady = true;
    status->packMv = (uint32_t)lroundf(packMv);
    status->cellMv = status->packMv / K_BATTERY_CELL_COUNT;
    status->currentPinMv = (uint32_t)lroundf(currentPinMv);
    status->currentMa = (uint32_t)lroundf(currentPinMv * K_BATTERY_CURRENT_SCALE);
    return true;
}

/* 부하가 없을 때의 셀 전압으로 잔량(0~100)을 구한다. ArduPilot BattEstimate.lua의 식과 기본 계수다.
   TODO: 이 배터리로 잰 계수가 아니다, 방전 기록이 있으면 ArduPilot battery_fit.py로 다시 구한다. */
static float KBattery_GetRestingPercent(const float cellMv)
{
    const float c1 = 111.56f;
    const float c2Mv = 3650.0f;
    const float c3 = 0.205f;
    const float c4 = 80.0f;
    const float percent = c1 * (1.0f - 1.0f / powf(1.0f + powf(cellMv / c2Mv, c4), c3));
    return KMath_Clamp(percent, 0.0f, K_BATTERY_PERCENT);
}

/* 쉬는 동안은 전압으로 쓴 용량을 맞추고, 부하가 있으면 전류를 적산한다.
   부하 때문에 떨어진 전압을 잔량으로 바꾸면 실제보다 훨씬 낮게 나오기 때문이다. */
static void KBattery_UpdateRemaining(KBatteryStatus *status, const bool armed, const TickType_t now,
                                     const uint32_t elapsedMs)
{
    static float usedMah;
    static bool resting = true; // 부팅 직후에도 바로 전압으로 맞춘다.
    static TickType_t lastLoad;

    if (status->state == K_BATTERY_NOT_DETECTED)
    {
        // 새로 연결한 배터리는 기다리지 않고 바로 전압으로 맞춘다.
        resting = true;
        status->usedMah = 0U;
        status->percent = 0U;
        return;
    }
    if (armed || status->currentMa > K_BATTERY_LOAD_MA)
    {
        resting = false;
        lastLoad = now;
    }
    else if (now - lastLoad >= pdMS_TO_TICKS(K_BATTERY_REST_MS))
    {
        resting = true;
    }

    if (resting)
    {
        const float percent = KBattery_GetRestingPercent((float)status->cellMv);
        usedMah = K_BATTERY_CAPACITY_MAH * (1.0f - percent / K_BATTERY_PERCENT);
    }
    else
    {
        usedMah += (float)status->currentMa * (float)elapsedMs / K_BATTERY_MS_PER_HOUR;
    }
    const float remaining = K_BATTERY_PERCENT * (1.0f - usedMah / K_BATTERY_CAPACITY_MAH);
    status->usedMah = (uint32_t)lroundf(usedMah);
    status->percent = (uint8_t)lroundf(KMath_Clamp(remaining, 0.0f, K_BATTERY_PERCENT));
}

static bool KBattery_IsWarning(const KBatteryState state)
{
    return state == K_BATTERY_LOW || state == K_BATTERY_CRITICAL;
}

static KBatteryState KBattery_GetNextState(const KBatteryState state, const uint32_t cellMv, const TickType_t now)
{
    static TickType_t sagStart;

    if (cellMv < K_BATTERY_DETECT_CELL_MV)
    {
        return K_BATTERY_NOT_DETECTED;
    }
    // 부하가 사라지면 전압이 다시 오르므로, 한번 경고한 배터리는 뺄 때까지 정상으로 되돌리지 않는다.
    if (KBattery_IsWarning(state))
    {
        return cellMv < K_BATTERY_CRITICAL_CELL_MV ? K_BATTERY_CRITICAL : state;
    }
    if (cellMv >= K_BATTERY_LOW_CELL_MV)
    {
        return K_BATTERY_OK;
    }
    if (state != K_BATTERY_SAG)
    {
        sagStart = now;
        return K_BATTERY_SAG;
    }
    return now - sagStart >= pdMS_TO_TICKS(K_BATTERY_LOW_DELAY_MS) ? K_BATTERY_LOW : K_BATTERY_SAG;
}

static void KBattery_SetLed(const bool on)
{
    // LED는 0일 때 켜진다.
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void KBattery_UpdateLed(const KBatteryState state, const TickType_t now)
{
    static bool blinking;

    if (KBattery_IsWarning(state))
    {
        const uint32_t blinkMs = state == K_BATTERY_CRITICAL ? K_BATTERY_CRITICAL_BLINK_MS : K_BATTERY_LOW_BLINK_MS;
        blinking = true;
        KBattery_SetLed((now / pdMS_TO_TICKS(blinkMs)) % 2U == 0U);
    }
    else if (blinking)
    {
        // gpio set으로 켠 LED를 끄지 않게, 경고가 끝날 때 한 번만 끈다.
        blinking = false;
        KBattery_SetLed(false);
    }
}

/* KLOG만 쓰므로 Release에서는 아무것도 하지 않는다. */
static void KBattery_LogState(const KBatteryStatus *status)
{
    const unsigned long cellMv = (unsigned long)status->cellMv;
    switch (status->state)
    {
    case K_BATTERY_LOW:
        KLOG_WARN("battery low: cell %lu mV", cellMv);
        break;
    case K_BATTERY_CRITICAL:
        KLOG_ERROR("battery critical: cell %lu mV, land now", cellMv);
        break;
    case K_BATTERY_NOT_DETECTED:
        KLOG_WARN("battery not detected (adc fail=%lu)", (unsigned long)status->failCount);
        break;
    default:
        break;
    }
}

bool KBattery_Init(void)
{
    const bool success = HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) == HAL_OK;
    return success;
}

void KBattery_Update(const bool armed)
{
    static TickType_t lastUpdate;

    // 모터 전류는 ESC PWM에 맞춰 끊기므로 한 번만 재면 0이 나올 수 있다. 매 주기 읽어 평균을 낸다.
    KBattery_TakeSample();
    const TickType_t now = xTaskGetTickCount();
    if (now - lastUpdate < pdMS_TO_TICKS(K_BATTERY_PERIOD_MS))
    {
        return;
    }
    const uint32_t elapsedMs = (uint32_t)((now - lastUpdate) * portTICK_PERIOD_MS);
    lastUpdate = now;

    KBatteryStatus status = sharedStatus;
    if (KBattery_UpdateMeasurement(&status))
    {
        status.state = KBattery_GetNextState(status.state, status.cellMv, now);
        KBattery_UpdateRemaining(&status, armed, now, elapsedMs);
    }
    else if (status.state == K_BATTERY_OK)
    {
        // 오래된 전압으로 시동하지 않게 한다. 저전압 경고와, 경고까지 시간을 세는 SAG는 유지한다.
        status.state = K_BATTERY_NOT_DETECTED;
    }

    if (status.state != sharedStatus.state)
    {
        KBattery_LogState(&status);
    }
    KBattery_UpdateLed(status.state, now);

    taskENTER_CRITICAL();
    sharedStatus = status;
    taskEXIT_CRITICAL();
}

void KBattery_GetStatus(KBatteryStatus *status)
{
    taskENTER_CRITICAL();
    *status = sharedStatus;
    taskEXIT_CRITICAL();
}
