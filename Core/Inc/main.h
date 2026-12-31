/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_G_Pin GPIO_PIN_2
#define LED_G_GPIO_Port GPIOE
#define LED_R_Pin GPIO_PIN_3
#define LED_R_GPIO_Port GPIOE
#define LED_B_Pin GPIO_PIN_4
#define LED_B_GPIO_Port GPIOE
#define BMI088AccelDrdy_Pin GPIO_PIN_14
#define BMI088AccelDrdy_GPIO_Port GPIOC
#define BMI088GyroDrdy_Pin GPIO_PIN_15
#define BMI088GyroDrdy_GPIO_Port GPIOC
#define BATT_VOLT_Pin GPIO_PIN_0
#define BATT_VOLT_GPIO_Port GPIOC
#define BATT_CURR_Pin GPIO_PIN_1
#define BATT_CURR_GPIO_Port GPIOC
#define BMI088_MISO_Pin GPIO_PIN_2
#define BMI088_MISO_GPIO_Port GPIOC
#define BMI088_MOSI_Pin GPIO_PIN_3
#define BMI088_MOSI_GPIO_Port GPIOC
#define ESC_TELEM_RX_Pin GPIO_PIN_7
#define ESC_TELEM_RX_GPIO_Port GPIOE
#define MOTOR4_Pin GPIO_PIN_9
#define MOTOR4_GPIO_Port GPIOE
#define MOTOR3_Pin GPIO_PIN_11
#define MOTOR3_GPIO_Port GPIOE
#define MOTOR2_Pin GPIO_PIN_13
#define MOTOR2_GPIO_Port GPIOE
#define MOTOR1_Pin GPIO_PIN_14
#define MOTOR1_GPIO_Port GPIOE
#define BARO_SCL_Pin GPIO_PIN_10
#define BARO_SCL_GPIO_Port GPIOB
#define BARO_SDA_Pin GPIO_PIN_11
#define BARO_SDA_GPIO_Port GPIOB
#define OSD_CS_Pin GPIO_PIN_12
#define OSD_CS_GPIO_Port GPIOB
#define GPS_TX_Pin GPIO_PIN_8
#define GPS_TX_GPIO_Port GPIOD
#define GPS_RX_Pin GPIO_PIN_9
#define GPS_RX_GPIO_Port GPIOD
#define ToF_LPn_Pin GPIO_PIN_14
#define ToF_LPn_GPIO_Port GPIOD
#define Buzzer_Pin GPIO_PIN_15
#define Buzzer_GPIO_Port GPIOD
#define ESP32_TX_Pin GPIO_PIN_6
#define ESP32_TX_GPIO_Port GPIOC
#define ESP32_RX_Pin GPIO_PIN_7
#define ESP32_RX_GPIO_Port GPIOC
#define LIDAR_TX_Pin GPIO_PIN_9
#define LIDAR_TX_GPIO_Port GPIOA
#define LIDAR_RX_Pin GPIO_PIN_10
#define LIDAR_RX_GPIO_Port GPIOA
#define BMI270_CS_Pin GPIO_PIN_15
#define BMI270_CS_GPIO_Port GPIOA
#define BMI088_SCK_Pin GPIO_PIN_3
#define BMI088_SCK_GPIO_Port GPIOD
#define BMI088_AccelCS_Pin GPIO_PIN_4
#define BMI088_AccelCS_GPIO_Port GPIOD
#define BMI088_GyroCS_Pin GPIO_PIN_5
#define BMI088_GyroCS_GPIO_Port GPIOD
#define BMI270_MOSI_Pin GPIO_PIN_6
#define BMI270_MOSI_GPIO_Port GPIOD
#define BMI270_SCK_Pin GPIO_PIN_3
#define BMI270_SCK_GPIO_Port GPIOB
#define BMI270_MISO_Pin GPIO_PIN_4
#define BMI270_MISO_GPIO_Port GPIOB
#define DEBUG_RX_Pin GPIO_PIN_5
#define DEBUG_RX_GPIO_Port GPIOB
#define DEBUG_TX_Pin GPIO_PIN_6
#define DEBUG_TX_GPIO_Port GPIOB
#define BMI270_DRDY_Pin GPIO_PIN_7
#define BMI270_DRDY_GPIO_Port GPIOB
#define TOF_SCL_Pin GPIO_PIN_8
#define TOF_SCL_GPIO_Port GPIOB
#define TOF_SDA_Pin GPIO_PIN_9
#define TOF_SDA_GPIO_Port GPIOB
#define BT_RX_Pin GPIO_PIN_0
#define BT_RX_GPIO_Port GPIOE
#define BT_TX_Pin GPIO_PIN_1
#define BT_TX_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
