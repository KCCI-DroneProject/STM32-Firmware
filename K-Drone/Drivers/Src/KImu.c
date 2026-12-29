#include "KImu.h"

#include <string.h>
#include "FreeRTOS.h"
#include "KLogger.h"
#include "main.h"
#include "semphr.h"
#include "spi.h"

/* BMI088 레지스터 (데이터시트 이름을 따른다) */
#define BMI088_ACC_CHIP_ID    0x00
#define BMI088_ACC_DATA       0x12
#define BMI088_ACC_CONF       0x40
#define BMI088_ACC_RANGE      0x41
#define BMI088_ACC_PWR_CONF   0x7C
#define BMI088_ACC_PWR_CTRL   0x7D
#define BMI088_ACC_SOFTRESET  0x7E
#define BMI088_GYRO_CHIP_ID   0x00
#define BMI088_GYRO_DATA      0x02
#define BMI088_GYRO_RANGE     0x0F
#define BMI088_GYRO_BANDWIDTH 0x10
#define BMI088_GYRO_LPM1      0x11
#define BMI088_GYRO_SOFTRESET 0x14

#define BMI088_ACC_CHIP_ID_VALUE  0x1E
#define BMI088_GYRO_CHIP_ID_VALUE 0x0F

/* BMI088 설정값은 ArduPilot(AP_InertialSensor_BMI088)과 같게 둔다. */
// 가속도: ODR 1600Hz, OSR2(LPF 약 234Hz), ±24g, 저전력 모드 해제
#define BMI088_ACC_CONF_VALUE      0x9C
#define BMI088_ACC_RANGE_24G       0x03
#define BMI088_ACC_PWR_CONF_ACTIVE 0x00
#define BMI088_ACC_PWR_CTRL_ON     0x04
// 자이로: ±2000dps, ODR 2000Hz, LPF 230Hz. 대역폭 레지스터는 bit7이 항상 1로 읽혀 0x80을 함께 쓴다.
// ArduPilot은 LPF 532Hz(0x80)를 쓰지만, 이 보드는 정지 상태에서도 230Hz 이상 대역에 간섭이 있어
// 자이로 노이즈가 데이터시트의 약 10배로 나온다. 230Hz로 낮추면 약 7배 줄어든다. (imu stat으로 측정)
#define BMI088_GYRO_RANGE_2000DPS   0x00
#define BMI088_GYRO_BANDWIDTH_VALUE 0x81
#define BMI088_GYRO_LPM1_NORMAL     0x00

#define BMI088_ACC_RANGE_G    24.0f
#define BMI088_GYRO_RANGE_DPS 2000.0f

/* BMI088 리셋·전원 전환 뒤 대기 시간 (데이터시트, Bosch API 기준) */
#define BMI088_ACC_RESET_DELAY_MS  1
#define BMI088_ACC_POWER_DELAY_MS  5
#define BMI088_GYRO_RESET_DELAY_MS 30

/* BMI270 레지스터 (데이터시트 이름을 따른다). 가속도 6바이트 바로 뒤에 자이로 6바이트가 있다. */
#define BMI270_CHIP_ID         0x00
#define BMI270_DATA            0x0C
#define BMI270_INTERNAL_STATUS 0x21
#define BMI270_ACC_CONF        0x40
#define BMI270_ACC_RANGE       0x41
#define BMI270_GYRO_CONF       0x42
#define BMI270_GYRO_RANGE      0x43
#define BMI270_INIT_CTRL       0x59
#define BMI270_INIT_DATA       0x5E
#define BMI270_PWR_CONF        0x7C
#define BMI270_PWR_CTRL        0x7D
#define BMI270_CMD             0x7E

#define BMI270_CHIP_ID_VALUE      0x24
#define BMI270_INIT_CTRL_START    0x00
#define BMI270_INIT_CTRL_DONE     0x01
#define BMI270_INIT_STATUS_MASK   0x0F
#define BMI270_INIT_STATUS_OK     0x01
#define BMI270_PWR_CONF_NO_SAVE   0x00

/* BMI270 설정값은 ArduPilot(AP_InertialSensor_BMI270)과 같게 둔다. */
// 가속도: ODR 1600Hz, 고성능 모드, OSR4(LPF 약 188Hz), ±16g
#define BMI270_ACC_CONF_VALUE  0x8C
#define BMI270_ACC_RANGE_16G   0x03
// 자이로: ODR 3200Hz, 고성능 필터·노이즈 모드, LPF 751Hz, ±2000dps(bit3 ois_range도 함께 켠다)
#define BMI270_GYRO_CONF_VALUE 0xED
#define BMI270_GYRO_RANGE_2000 0x08
// 가속도, 자이로, 온도 센서 켜기 (보조 인터페이스 끔)
#define BMI270_PWR_CTRL_ON     0x0E

#define BMI270_ACC_RANGE_G    16.0f
#define BMI270_GYRO_RANGE_DPS 2000.0f

/* BMI270 리셋·설정 업로드 뒤 대기 시간 (데이터시트, ArduPilot 기준) */
#define BMI270_RESET_DELAY_MS    5
#define BMI270_MODE_DELAY_MS     1
#define BMI270_CONFIG_DELAY_MS   20
/* 설정 파일 업로드가 가끔 실패해 ArduPilot처럼 리셋부터 다시 시도한다. */
#define BMI270_INIT_RETRY        5
#define BMI270_UPLOAD_TIMEOUT_MS 100

/* 공통 */
#define K_IMU_SOFTRESET_CMD   0xB6
#define K_IMU_SPI_READ        0x80
#define K_IMU_RAW_FULL_SCALE  32768.0f
#define K_IMU_GRAVITY_MSS     9.80665f
#define K_IMU_DEG_TO_RAD      0.017453293f
#define K_IMU_SPI_TIMEOUT_MS  10
/* 쓰기가 가끔 무시되어 읽어서 확인하고 다시 쓴다. (ArduPilot과 같은 횟수) */
#define K_IMU_WRITE_RETRY     8
#define K_IMU_AXIS_DATA_SIZE  6
#define K_IMU_MAX_READ_SIZE   (K_IMU_AXIS_DATA_SIZE * 2)
/* 주소 1바이트 + 버리는 바이트 1개 + 데이터 */
#define K_IMU_SPI_BUFFER_SIZE (2 + K_IMU_MAX_READ_SIZE)

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *csPort;
    uint16_t csPin;
    // BMI088 가속도와 BMI270은 SPI로 읽을 때 주소 다음에 의미 없는 바이트가 하나 더 온다.
    uint8_t dummyBytes;
} KImuDevice;

static const KImuDevice BMI088_ACCEL = {&hspi2, BMI088_AccelCS_GPIO_Port, BMI088_AccelCS_Pin, 1};
static const KImuDevice BMI088_GYRO = {&hspi2, BMI088_GyroCS_GPIO_Port, BMI088_GyroCS_Pin, 0};
static const KImuDevice BMI270 = {&hspi3, BMI270_CS_GPIO_Port, BMI270_CS_Pin, 1};

static bool isReady[K_IMU_COUNT] = {false};
/* 비행 태스크와 CLI 명령(imu)이 같은 IMU를 읽으므로 IMU마다 잠근다. 두 IMU는 SPI 버스가 달라 따로 잠근다. */
static StaticSemaphore_t lockBuffers[K_IMU_COUNT];
static SemaphoreHandle_t locks[K_IMU_COUNT];

static bool KImu_ReadRegisters(const KImuDevice *device, const uint8_t reg, uint8_t *data, const uint8_t size)
{
    if (size > K_IMU_MAX_READ_SIZE)
    {
        return false;
    }

    uint8_t tx[K_IMU_SPI_BUFFER_SIZE] = {0};
    uint8_t rx[K_IMU_SPI_BUFFER_SIZE] = {0};
    const uint8_t headerSize = 1 + device->dummyBytes;
    tx[0] = reg | K_IMU_SPI_READ;

    HAL_GPIO_WritePin(device->csPort, device->csPin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(device->spi, tx, rx, headerSize + size, K_IMU_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(device->csPort, device->csPin, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        return false;
    }
    memcpy(data, &rx[headerSize], size);
    return true;
}

static bool KImu_WriteRegister(const KImuDevice *device, const uint8_t reg, const uint8_t value)
{
    uint8_t tx[2] = {reg, value};

    HAL_GPIO_WritePin(device->csPort, device->csPin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_Transmit(device->spi, tx, sizeof(tx), K_IMU_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(device->csPort, device->csPin, GPIO_PIN_SET);

    return status == HAL_OK;
}

static bool KImu_WriteChecked(const KImuDevice *device, const uint8_t reg, const uint8_t value)
{
    for (uint8_t i = 0; i < K_IMU_WRITE_RETRY; i++)
    {
        uint8_t readBack = 0;
        if (KImu_WriteRegister(device, reg, value) && KImu_ReadRegisters(device, reg, &readBack, 1) &&
            readBack == value)
        {
            return true;
        }
    }
    KLOG_ERROR("IMU write fail reg 0x%02X", reg);
    return false;
}

/* 전원 설정은 센서가 모드를 바꾸는 동안 바로 읽으면 이전 값이 나온다. 그래서 쓰고 기다린 뒤 확인한다. */
static bool KImu_WritePowerChecked(const KImuDevice *device, const uint8_t reg, const uint8_t value,
                                   const uint32_t delayMs)
{
    uint8_t readBack = 0;
    for (uint8_t i = 0; i < K_IMU_WRITE_RETRY; i++)
    {
        if (!KImu_WriteRegister(device, reg, value))
        {
            continue;
        }
        HAL_Delay(delayMs);
        if (KImu_ReadRegisters(device, reg, &readBack, 1) && readBack == value)
        {
            return true;
        }
    }
    KLOG_ERROR("IMU power write fail reg 0x%02X read 0x%02X", reg, readBack);
    return false;
}

/* 센서가 빠지거나 전원이 끊기면 SPI는 성공하고 데이터만 모두 0x00이나 0xFF로 읽힌다.
   한 축이 0이나 -1인 것은 정상이므로 전체가 같을 때만 true다. */
static bool KImu_IsBlank(const uint8_t *data, const uint8_t size)
{
    if (data[0] != 0x00 && data[0] != 0xFF)
    {
        return false;
    }
    for (uint8_t i = 1; i < size; i++)
    {
        if (data[i] != data[0])
        {
            return false;
        }
    }
    return true;
}

/* 센서 데이터는 축마다 2바이트, 하위 바이트가 먼저 온다. */
static float KImu_ToFloat(const uint8_t *bytes, const uint8_t axis)
{
    const int16_t raw = (int16_t)((uint16_t)bytes[axis * 2] | ((uint16_t)bytes[axis * 2 + 1] << 8));
    return (float)raw;
}

static bool KImu_InitBmi088Accel(void)
{
    uint8_t chipId = 0;

    // 가속도 센서는 전원이 켜지거나 리셋되면 I2C 모드로 시작하고, CS 상승 에지를 한 번 받아야 SPI 모드가 된다.
    // 그래서 리셋 전후의 첫 읽기는 결과를 버린다.
    (void)KImu_ReadRegisters(&BMI088_ACCEL, BMI088_ACC_CHIP_ID, &chipId, 1);
    if (!KImu_WriteRegister(&BMI088_ACCEL, BMI088_ACC_SOFTRESET, K_IMU_SOFTRESET_CMD))
    {
        return false;
    }
    HAL_Delay(BMI088_ACC_RESET_DELAY_MS);
    (void)KImu_ReadRegisters(&BMI088_ACCEL, BMI088_ACC_CHIP_ID, &chipId, 1);

    if (!KImu_ReadRegisters(&BMI088_ACCEL, BMI088_ACC_CHIP_ID, &chipId, 1) || chipId != BMI088_ACC_CHIP_ID_VALUE)
    {
        KLOG_ERROR("BMI088 accel chip id 0x%02X", chipId);
        return false;
    }

    // 리셋 직후는 suspend 모드라 전원 설정마다 기다린 뒤 확인하고 다음 설정을 쓴다.
    if (!KImu_WritePowerChecked(&BMI088_ACCEL, BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_CONF_ACTIVE,
                                BMI088_ACC_POWER_DELAY_MS) ||
        !KImu_WritePowerChecked(&BMI088_ACCEL, BMI088_ACC_PWR_CTRL, BMI088_ACC_PWR_CTRL_ON, BMI088_ACC_POWER_DELAY_MS))
    {
        return false;
    }

    return KImu_WriteChecked(&BMI088_ACCEL, BMI088_ACC_CONF, BMI088_ACC_CONF_VALUE) &&
           KImu_WriteChecked(&BMI088_ACCEL, BMI088_ACC_RANGE, BMI088_ACC_RANGE_24G);
}

static bool KImu_InitBmi088Gyro(void)
{
    uint8_t chipId = 0;
    if (!KImu_ReadRegisters(&BMI088_GYRO, BMI088_GYRO_CHIP_ID, &chipId, 1) || chipId != BMI088_GYRO_CHIP_ID_VALUE)
    {
        KLOG_ERROR("BMI088 gyro chip id 0x%02X", chipId);
        return false;
    }

    // 리셋이 실패하면 이어지는 설정 확인에서 걸러진다.
    (void)KImu_WriteRegister(&BMI088_GYRO, BMI088_GYRO_SOFTRESET, K_IMU_SOFTRESET_CMD);
    HAL_Delay(BMI088_GYRO_RESET_DELAY_MS);

    return KImu_WriteChecked(&BMI088_GYRO, BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000DPS) &&
           KImu_WriteChecked(&BMI088_GYRO, BMI088_GYRO_BANDWIDTH, BMI088_GYRO_BANDWIDTH_VALUE) &&
           KImu_WriteChecked(&BMI088_GYRO, BMI088_GYRO_LPM1, BMI088_GYRO_LPM1_NORMAL);
}

/* BMI270은 전원을 켤 때마다 센서 안의 기능을 돌리는 설정 파일을 받아야 측정을 시작한다. */
static bool KImu_UploadBmi270Config(void)
{
    /*
     * Bosch BMI270 Sensor API의 maximum FIFO 설정 파일. (ArduPilot AP_InertialSensor_BMI270.cpp에서 가져옴)
     *
     * Copyright (c) 2020 Bosch Sensortec GmbH. All rights reserved.
     *
     * BSD-3-Clause
     *
     * Redistribution and use in source and binary forms, with or without
     * modification, are permitted provided that the following conditions are met:
     *
     * 1. Redistributions of source code must retain the above copyright
     *    notice, this list of conditions and the following disclaimer.
     *
     * 2. Redistributions in binary form must reproduce the above copyright
     *    notice, this list of conditions and the following disclaimer in the
     *    documentation and/or other materials provided with the distribution.
     *
     * 3. Neither the name of the copyright holder nor the names of its
     *    contributors may be used to endorse or promote products derived from
     *    this software without specific prior written permission.
     *
     * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
     * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
     * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
     * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
     * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
     * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
     * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
     * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
     * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
     * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
     * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
     * POSSIBILITY OF SUCH DAMAGE.
     */
    static const uint8_t CONFIG[] = {
        0xC8, 0x2E, 0x00, 0x2E, 0x80, 0x2E, 0x1A, 0x00, 0xC8, 0x2E, 0x00, 0x2E, 0xC8, 0x2E, 0x00, 0x2E,
        0xC8, 0x2E, 0x00, 0x2E, 0xC8, 0x2E, 0x00, 0x2E, 0xC8, 0x2E, 0x00, 0x2E, 0xC8, 0x2E, 0x00, 0x2E,
        0x90, 0x32, 0x21, 0x2E, 0x59, 0xF5, 0x10, 0x30, 0x21, 0x2E, 0x6A, 0xF5, 0x1A, 0x24, 0x22, 0x00,
        0x80, 0x2E, 0x3B, 0x00, 0xC8, 0x2E, 0x44, 0x47, 0x22, 0x00, 0x37, 0x00, 0xA4, 0x00, 0xFF, 0x0F,
        0xD1, 0x00, 0x07, 0xAD, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1,
        0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1,
        0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1, 0x80, 0x2E, 0x00, 0xC1,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x24, 0xFC, 0xF5, 0x80, 0x30, 0x40, 0x42, 0x50, 0x50,
        0x00, 0x30, 0x12, 0x24, 0xEB, 0x00, 0x03, 0x30, 0x00, 0x2E, 0xC1, 0x86, 0x5A, 0x0E, 0xFB, 0x2F,
        0x21, 0x2E, 0xFC, 0xF5, 0x13, 0x24, 0x63, 0xF5, 0xE0, 0x3C, 0x48, 0x00, 0x22, 0x30, 0xF7, 0x80,
        0xC2, 0x42, 0xE1, 0x7F, 0x3A, 0x25, 0xFC, 0x86, 0xF0, 0x7F, 0x41, 0x33, 0x98, 0x2E, 0xC2, 0xC4,
        0xD6, 0x6F, 0xF1, 0x30, 0xF1, 0x08, 0xC4, 0x6F, 0x11, 0x24, 0xFF, 0x03, 0x12, 0x24, 0x00, 0xFC,
        0x61, 0x09, 0xA2, 0x08, 0x36, 0xBE, 0x2A, 0xB9, 0x13, 0x24, 0x38, 0x00, 0x64, 0xBB, 0xD1, 0xBE,
        0x94, 0x0A, 0x71, 0x08, 0xD5, 0x42, 0x21, 0xBD, 0x91, 0xBC, 0xD2, 0x42, 0xC1, 0x42, 0x00, 0xB2,
        0xFE, 0x82, 0x05, 0x2F, 0x50, 0x30, 0x21, 0x2E, 0x21, 0xF2, 0x00, 0x2E, 0x00, 0x2E, 0xD0, 0x2E,
        0xF0, 0x6F, 0x02, 0x30, 0x02, 0x42, 0x20, 0x26, 0xE0, 0x6F, 0x02, 0x31, 0x03, 0x40, 0x9A, 0x0A,
        0x02, 0x42, 0xF0, 0x37, 0x05, 0x2E, 0x5E, 0xF7, 0x10, 0x08, 0x12, 0x24, 0x1E, 0xF2, 0x80, 0x42,
        0x83, 0x84, 0xF1, 0x7F, 0x0A, 0x25, 0x13, 0x30, 0x83, 0x42, 0x3B, 0x82, 0xF0, 0x6F, 0x00, 0x2E,
        0x00, 0x2E, 0xD0, 0x2E, 0x12, 0x40, 0x52, 0x42, 0x00, 0x2E, 0x12, 0x40, 0x52, 0x42, 0x3E, 0x84,
        0x00, 0x40, 0x40, 0x42, 0x7E, 0x82, 0xE1, 0x7F, 0xF2, 0x7F, 0x98, 0x2E, 0x6A, 0xD6, 0x21, 0x30,
        0x23, 0x2E, 0x61, 0xF5, 0xEB, 0x2C, 0xE1, 0x6F
    };

    // 주소 다음에 설정 파일 전체를 CS를 내린 채 한 번에 보낸다.
    uint8_t reg = BMI270_INIT_DATA;
    HAL_GPIO_WritePin(BMI270.csPort, BMI270.csPin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(BMI270.spi, &reg, 1, K_IMU_SPI_TIMEOUT_MS);
    if (status == HAL_OK)
    {
        status = HAL_SPI_Transmit(BMI270.spi, CONFIG, sizeof(CONFIG), BMI270_UPLOAD_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(BMI270.csPort, BMI270.csPin, GPIO_PIN_SET);
    return status == HAL_OK;
}

static bool KImu_TryInitBmi270(void)
{
    uint8_t chipId = 0;

    // BMI088 가속도 센서처럼 I2C 모드로 시작하므로 리셋 전후의 첫 읽기는 결과를 버린다.
    (void)KImu_ReadRegisters(&BMI270, BMI270_CHIP_ID, &chipId, 1);
    HAL_Delay(BMI270_MODE_DELAY_MS);
    if (!KImu_WriteRegister(&BMI270, BMI270_CMD, K_IMU_SOFTRESET_CMD))
    {
        return false;
    }
    HAL_Delay(BMI270_RESET_DELAY_MS);
    (void)KImu_ReadRegisters(&BMI270, BMI270_CHIP_ID, &chipId, 1);
    HAL_Delay(BMI270_MODE_DELAY_MS);

    if (!KImu_ReadRegisters(&BMI270, BMI270_CHIP_ID, &chipId, 1) || chipId != BMI270_CHIP_ID_VALUE)
    {
        KLOG_WARN("BMI270 chip id 0x%02X", chipId);
        return false;
    }

    // 리셋 직후는 절전 모드라 쓰기 사이에 450us 이상 쉬어야 한다. 그래서 확인 읽기 없이 쓰고 기다린다.
    if (!KImu_WriteRegister(&BMI270, BMI270_PWR_CONF, BMI270_PWR_CONF_NO_SAVE))
    {
        return false;
    }
    HAL_Delay(BMI270_MODE_DELAY_MS);

    if (!KImu_WriteChecked(&BMI270, BMI270_INIT_CTRL, BMI270_INIT_CTRL_START) || !KImu_UploadBmi270Config() ||
        !KImu_WriteChecked(&BMI270, BMI270_INIT_CTRL, BMI270_INIT_CTRL_DONE))
    {
        return false;
    }
    HAL_Delay(BMI270_CONFIG_DELAY_MS);

    uint8_t status = 0;
    if (!KImu_ReadRegisters(&BMI270, BMI270_INTERNAL_STATUS, &status, 1) ||
        (status & BMI270_INIT_STATUS_MASK) != BMI270_INIT_STATUS_OK)
    {
        KLOG_WARN("BMI270 config status 0x%02X", status);
        return false;
    }

    return KImu_WriteChecked(&BMI270, BMI270_ACC_CONF, BMI270_ACC_CONF_VALUE) &&
           KImu_WriteChecked(&BMI270, BMI270_ACC_RANGE, BMI270_ACC_RANGE_16G) &&
           KImu_WriteChecked(&BMI270, BMI270_GYRO_CONF, BMI270_GYRO_CONF_VALUE) &&
           KImu_WriteChecked(&BMI270, BMI270_GYRO_RANGE, BMI270_GYRO_RANGE_2000) &&
           KImu_WriteChecked(&BMI270, BMI270_PWR_CTRL, BMI270_PWR_CTRL_ON);
}

static bool KImu_InitBmi270(void)
{
    for (uint8_t i = 0; i < BMI270_INIT_RETRY; i++)
    {
        if (KImu_TryInitBmi270())
        {
            return true;
        }
    }
    return false;
}

static bool KImu_ReadBmi088(KImuData *data)
{
    uint8_t acc[K_IMU_AXIS_DATA_SIZE];
    uint8_t gyro[K_IMU_AXIS_DATA_SIZE];
    if (!KImu_ReadRegisters(&BMI088_ACCEL, BMI088_ACC_DATA, acc, sizeof(acc)) ||
        !KImu_ReadRegisters(&BMI088_GYRO, BMI088_GYRO_DATA, gyro, sizeof(gyro)))
    {
        return false;
    }
    // 가속도와 자이로는 CS가 달라 하나만 빠질 수 있으므로 따로 검사한다.
    if (KImu_IsBlank(acc, sizeof(acc)) || KImu_IsBlank(gyro, sizeof(gyro)))
    {
        return false;
    }

    const float accScale = BMI088_ACC_RANGE_G * K_IMU_GRAVITY_MSS / K_IMU_RAW_FULL_SCALE;
    const float gyroScale = BMI088_GYRO_RANGE_DPS * K_IMU_DEG_TO_RAD / K_IMU_RAW_FULL_SCALE;

    // 센서 축을 기체 축으로 바꾼다. 센서가 뒤집혀 90도 돌아가 있다. (ArduPilot hwdef: ROTATION_ROLL_180_YAW_270)
    data->accX = -KImu_ToFloat(acc, 1) * accScale;
    data->accY = -KImu_ToFloat(acc, 0) * accScale;
    data->accZ = -KImu_ToFloat(acc, 2) * accScale;
    data->gyroX = -KImu_ToFloat(gyro, 1) * gyroScale;
    data->gyroY = -KImu_ToFloat(gyro, 0) * gyroScale;
    data->gyroZ = -KImu_ToFloat(gyro, 2) * gyroScale;
    return true;
}

static bool KImu_ReadBmi270(KImuData *data)
{
    // 가속도와 자이로를 한 번에 읽어 같은 시점의 값을 얻는다.
    uint8_t raw[K_IMU_MAX_READ_SIZE];
    if (!KImu_ReadRegisters(&BMI270, BMI270_DATA, raw, sizeof(raw)) || KImu_IsBlank(raw, sizeof(raw)))
    {
        return false;
    }
    const uint8_t *const acc = &raw[0];
    const uint8_t *const gyro = &raw[K_IMU_AXIS_DATA_SIZE];

    const float accScale = BMI270_ACC_RANGE_G * K_IMU_GRAVITY_MSS / K_IMU_RAW_FULL_SCALE;
    const float gyroScale = BMI270_GYRO_RANGE_DPS * K_IMU_DEG_TO_RAD / K_IMU_RAW_FULL_SCALE;

    // 센서 축을 기체 축으로 바꾼다. 센서가 뒤집혀 있다. (ArduPilot hwdef: ROTATION_ROLL_180)
    data->accX = KImu_ToFloat(acc, 0) * accScale;
    data->accY = -KImu_ToFloat(acc, 1) * accScale;
    data->accZ = -KImu_ToFloat(acc, 2) * accScale;
    data->gyroX = KImu_ToFloat(gyro, 0) * gyroScale;
    data->gyroY = -KImu_ToFloat(gyro, 1) * gyroScale;
    data->gyroZ = -KImu_ToFloat(gyro, 2) * gyroScale;
    return true;
}

bool KImu_Init(void)
{
    isReady[K_IMU_BMI088] = KImu_InitBmi088Accel() && KImu_InitBmi088Gyro();
    isReady[K_IMU_BMI270] = KImu_InitBmi270();

    KLOG_INFO("BMI088 %s, BMI270 %s", isReady[K_IMU_BMI088] ? "ready" : "fail", isReady[K_IMU_BMI270] ? "ready" : "fail");

    // FreeRTOS 객체를 만들면 스케줄러 시작 전까지 인터럽트가 막혀 HAL_Delay가 끝나지 않으므로, 설정이 모두 끝난 뒤에 만든다.
    for (uint8_t id = 0; id < K_IMU_COUNT; id++)
    {
        locks[id] = xSemaphoreCreateMutexStatic(&lockBuffers[id]);
        configASSERT(locks[id] != NULL);
    }
    return isReady[K_IMU_BMI088] && isReady[K_IMU_BMI270];
}

bool KImu_Read(const KImuId id, KImuData *data)
{
    if (id >= K_IMU_COUNT || !isReady[id] || xSemaphoreTake(locks[id], pdMS_TO_TICKS(K_IMU_SPI_TIMEOUT_MS)) != pdTRUE)
    {
        return false;
    }
    const bool success = id == K_IMU_BMI088 ? KImu_ReadBmi088(data) : KImu_ReadBmi270(data);
    xSemaphoreGive(locks[id]);
    return success;
}
