#include "KMotor.h"

#include "FreeRTOS.h"
#include "KDefine.h"
#include "KLogger.h"
#include "task.h"
#include "tim.h"

#define K_MOTOR_STOP_PULSE_US 1000U
#define K_MOTOR_TEST_PULSE_US 1000U
#define K_MOTOR_READY_MS      10000U
#define K_MOTOR_TEST_MS       500U
#define K_MOTOR_STOP_MS       100U
#define K_MOTOR_PIN_SAMPLES   25U

/* MicoAir743v2의 M1~M4는 TIM1 채널 4~1 순서다. */
static const uint32_t motorChannels[K_MOTOR_COUNT] = {
    TIM_CHANNEL_4, TIM_CHANNEL_3, TIM_CHANNEL_2, TIM_CHANNEL_1,
};

#if K_DEBUG
static void KMotor_LogTestPins(void)
{
    static const uint16_t pins[K_MOTOR_COUNT] = {
        GPIO_PIN_14, GPIO_PIN_13, GPIO_PIN_11, GPIO_PIN_9,
    };
    unsigned int highCounts[K_MOTOR_COUNT] = {0};

    /* 준비 구간 중간에 1 ms 간격으로 네 핀을 동시에 읽는다. */
    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_READY_MS / 2U));
    for (uint8_t sample = 0; sample < K_MOTOR_PIN_SAMPLES; ++sample)
    {
        const uint32_t levels = GPIOE->IDR;
        for (uint8_t i = 0; i < K_MOTOR_COUNT; ++i)
        {
            if ((levels & pins[i]) != 0U)
            {
                ++highCounts[i];
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }
    KLOG_INFO("FC PWM high samples /%u  M1=%u M2=%u M3=%u M4=%u", K_MOTOR_PIN_SAMPLES,
              highCounts[0], highCounts[1], highCounts[2], highCounts[3]);
}
#endif

static bool KMotor_StopTestChannels(const uint32_t *const channels, const uint8_t channelCount)
{
    bool stopped = true;
    for (uint8_t i = 0; i < channelCount; ++i)
    {
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0U);
        if (HAL_TIM_PWM_Stop(&htim1, channels[i]) != HAL_OK)
        {
            stopped = false;
        }
    }
    return stopped;
}

static bool KMotor_TestChannels(const uint32_t *const channels, const uint8_t channelCount)
{
    /* 현재 TIM1 카운터는 1 MHz라 CCR에 펄스 폭을 µs 단위로 쓴다. */
    for (uint8_t i = 0; i < channelCount; ++i)
    {
        const uint32_t channel = channels[i];
        __HAL_TIM_SET_COMPARE(&htim1, channel, K_MOTOR_STOP_PULSE_US);
        if (HAL_TIM_PWM_Start(&htim1, channel) != HAL_OK)
        {
            (void)KMotor_StopTestChannels(channels, i + 1U);
            return false;
        }
    }

    TickType_t readyStart = xTaskGetTickCount();
#if K_DEBUG
    if (channelCount == K_MOTOR_COUNT)
    {
        KMotor_LogTestPins();
    }
#endif
    xTaskDelayUntil(&readyStart, pdMS_TO_TICKS(K_MOTOR_READY_MS));
    for (uint8_t i = 0; i < channelCount; ++i)
    {
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], K_MOTOR_TEST_PULSE_US);
    }
    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_TEST_MS));

    /* 정지 펄스를 여러 프레임 보낸 뒤 신호 출력을 끈다. */
    for (uint8_t i = 0; i < channelCount; ++i)
    {
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], K_MOTOR_STOP_PULSE_US);
    }
    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_STOP_MS));
    return KMotor_StopTestChannels(channels, channelCount);
}

bool KMotor_Test(const uint8_t motorNumber)
{
    if (motorNumber == 0U || motorNumber > K_MOTOR_COUNT)
    {
        return false;
    }
    return KMotor_TestChannels(&motorChannels[motorNumber - 1U], 1U);
}

bool KMotor_TestAll(void)
{
    return KMotor_TestChannels(motorChannels, K_MOTOR_COUNT);
}
