#include "KGpioCmd.h"

#include <strings.h>

#include "main.h"

/* 가장 긴 핀 이름("b088a_drdy", 10자) + '\0' 보다 여유 있게 잡는다.
   이보다 긴 입력은 KCmd_NextWord가 거부하므로 usage가 출력된다. */
#define K_GPIO_NAME_SIZE 12

/* 명령으로 확인할 GPIO 한 개의 정보 */
typedef struct
{
    const char *name;  /* 명령에 입력하는 이름 (대소문자 무시) */
    const char *label; /* 출력에 표시할 MCU 핀 이름 ("PE3"). 포트 주소로 계산하지 않고 표에 적어둔다. */
    GPIO_TypeDef *port;
    uint16_t pin;
    bool isOutput; /* CubeMX에서 GPIO_Output으로 설정한 핀 */
    bool writable; /* gpio set 허용 여부 */
} KGpioPin;

/* CubeMX에서 GPIO(Output, EXTI)로 설정한 핀 목록.
   SPI의 SCK/MISO/MOSI는 알터네이트 기능이라 넣지 않는다.
   포트·핀 번호는 main.h에 생성된 매크로를 쓰므로 CubeMX에서 핀을 옮겨도 이 표는 고칠 필요가 없다.
   단, label은 직접 적은 문자열이라 핀을 옮기면 함께 고친다.

   writable:
   - LED, 부저만 true. 켜고 꺼서 눈·귀로 동작을 확인하는 용도다.
   - CS 핀은 false. 센서 드라이버가 SPI 통신 중일 때 CS를 바꾸면 통신이 깨진다.
   - DRDY 핀은 입력이라 false. */
static const KGpioPin PINS[] = {
    /* gpio.c 초기화에서 SET으로 시작한다. active-low면 0일 때 켜진다. (보드에서 확인 필요) */
    {"led_r", "PE3", LED_R_GPIO_Port, LED_R_Pin, true, true},
    {"led_g", "PE2", LED_G_GPIO_Port, LED_G_Pin, true, true},
    {"led_b", "PE4", LED_B_GPIO_Port, LED_B_Pin, true, true},
    /* gpio.c 초기화에서 RESET으로 시작한다.
       수동(passive) 부저라면 1로 두어도 소리가 계속 나지 않고 바뀌는 순간에만 딸깍한다. */
    {"buzzer", "PD15", Buzzer_GPIO_Port, Buzzer_Pin, true, true},

    /* SPI CS: 평소 High(선택 해제), 통신할 때만 Low */
    {"b270_cs", "PA15", BMI270_CS_GPIO_Port, BMI270_CS_Pin, true, false},
    {"osd_cs", "PB12", OSD_CS_GPIO_Port, OSD_CS_Pin, true, false},
    {"b088a_cs", "PD4", BMI088_AccelCS_GPIO_Port, BMI088_AccelCS_Pin, true, false},
    {"b088g_cs", "PD5", BMI088_GyroCS_GPIO_Port, BMI088_GyroCS_Pin, true, false},

    /* 센서 Data Ready (EXTI, 풀다운).
       센서를 설정하기 전에는 신호를 내지 않으므로 0이 정상이다. 0만으로는 연결 여부를 알 수 없다. */
    {"b270_drdy", "PB7", BMI270_DRDY_GPIO_Port, BMI270_DRDY_Pin, false, false},
    {"b088a_drdy", "PC14", BMI088AccelDrdy_GPIO_Port, BMI088AccelDrdy_Pin, false, false},
    {"b088g_drdy", "PC15", BMI088GyroDrdy_GPIO_Port, BMI088GyroDrdy_Pin, false, false},
};

/* args에서 핀 이름을 읽어 PINS에서 찾는다. 이름이 없거나 목록에 없으면 NULL. */
static const KGpioPin *KGpioCmd_NextPin(const char **args)
{
    char name[K_GPIO_NAME_SIZE];
    if (!KCmd_NextWord(args, name, sizeof(name)))
    {
        return NULL;
    }

    for (uint8_t i = 0; i < K_CMD_COUNT(PINS); ++i)
    {
        if (strcasecmp(name, PINS[i].name) == 0)
        {
            return &PINS[i];
        }
    }
    return NULL;
}

/* 출력 핀도 IDR(입력 데이터 레지스터)을 읽는다.
   ODR(내보내려는 값)이 아니라 실제 핀 전압 레벨이라, 핀이 GND/VCC에 단락되면 set한 값과 다르게 나온다. */
static uint8_t KGpioCmd_ReadLevel(const KGpioPin *pin)
{
    return HAL_GPIO_ReadPin(pin->port, pin->pin) == GPIO_PIN_SET ? 1 : 0;
}

/* gpio list: 모든 핀의 이름, MCU 핀, 방향, 현재 레벨을 한 줄씩 출력한다. */
static bool KGpioCmd_List(const char *args)
{
    (void)args;
    for (uint8_t i = 0; i < K_CMD_COUNT(PINS); ++i)
    {
        const KGpioPin *const pin = &PINS[i];
        /* 이름 열 폭 10 = 가장 긴 이름 길이. 열을 맞춰 읽기 쉽게 한다. */
        KCmd_Printf("  %-10s %-4s %-3s %u\r\n", pin->name, pin->label, pin->isOutput ? "out" : "in",
                    KGpioCmd_ReadLevel(pin));
    }
    return true;
}

/* gpio read <name>: 핀 하나의 레벨을 "name=레벨"로 출력한다. */
static bool KGpioCmd_Read(const char *args)
{
    const KGpioPin *const pin = KGpioCmd_NextPin(&args);
    if (pin == NULL)
    {
        return false;
    }

    KCmd_Printf("%s=%u\r\n", pin->name, KGpioCmd_ReadLevel(pin));
    return true;
}

/* gpio set <name> <0|1>: writable 핀의 출력 레벨을 바꾸고, 바꾼 뒤 실제 레벨을 출력한다.
   shortcut: LED·부저를 다른 모듈이 쓰지 않아 동시 접근 보호가 없다, 상태 LED나 부저 알림 기능이 생기면 그 모듈과 충돌하지 않게 정리한다. */
static bool KGpioCmd_Set(const char *args)
{
    const KGpioPin *const pin = KGpioCmd_NextPin(&args);
    if (pin == NULL || !pin->writable)
    {
        return false;
    }

    int32_t level;
    if (!KCmd_NextInt(&args, 0, 1, &level))
    {
        return false;
    }

    HAL_GPIO_WritePin(pin->port, pin->pin, level == 1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    /* 쓴 값이 아니라 다시 읽은 값을 출력해 실제로 바뀌었는지 보여준다. */
    KCmd_Printf("%s=%u\r\n", pin->name, KGpioCmd_ReadLevel(pin));
    return true;
}

KCmdGroup KGpioCmd_Get(void)
{
    static const KCmd commands[] = {
        {"list", "", "print all pins: name, pin, direction, level", KGpioCmd_List, NULL},
        {"read", "<name>", "print pin level (names: gpio list)", KGpioCmd_Read, NULL},
        {"set", "<name> <0|1>", "set output level (led_r/g/b, buzzer only)", KGpioCmd_Set, NULL},
    };
    return (KCmdGroup){
        .name = "gpio",
        .desc = "read GPIO pins and drive LED/buzzer",
        .commands = commands,
        .commandCount = K_CMD_COUNT(commands),
    };
}
