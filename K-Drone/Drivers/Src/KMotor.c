#include "KMotor.h"

#include "FreeRTOS.h"
#include "KDefine.h"
#include "task.h"
#include "tim.h"

#define K_MOTOR_STOP_PULSE_US 1000U
#define K_MOTOR_TEST_PULSE_US 1150U
#define K_MOTOR_READY_MS      3000U
#define K_MOTOR_TEST_MS       500U
#define K_MOTOR_STOP_MS       100U

bool KMotor_Test(const uint8_t motorNumber)
{
    /* MicoAir743v2의 M1~M4는 TIM1 채널 4~1 순서다. */
    static const uint32_t channels[K_MOTOR_COUNT] = {
        TIM_CHANNEL_4, TIM_CHANNEL_3, TIM_CHANNEL_2, TIM_CHANNEL_1,
    };

    if (motorNumber == 0U || motorNumber > K_MOTOR_COUNT)
    {
        return false;
    }

    const uint32_t channel = channels[motorNumber - 1U];

    /* 현재 TIM1 카운터는 1 MHz라 CCR에 펄스 폭을 µs 단위로 쓴다. */
    __HAL_TIM_SET_COMPARE(&htim1, channel, K_MOTOR_STOP_PULSE_US);
    if (HAL_TIM_PWM_Start(&htim1, channel) != HAL_OK)
    {
        __HAL_TIM_SET_COMPARE(&htim1, channel, 0U);
        (void)HAL_TIM_PWM_Stop(&htim1, channel);
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_READY_MS));
    __HAL_TIM_SET_COMPARE(&htim1, channel, K_MOTOR_TEST_PULSE_US);
    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_TEST_MS));

    /* 정지 펄스를 여러 프레임 보낸 뒤 신호 출력을 끈다. */
    __HAL_TIM_SET_COMPARE(&htim1, channel, K_MOTOR_STOP_PULSE_US);
    vTaskDelay(pdMS_TO_TICKS(K_MOTOR_STOP_MS));
    __HAL_TIM_SET_COMPARE(&htim1, channel, 0U);
    return HAL_TIM_PWM_Stop(&htim1, channel) == HAL_OK;
}
