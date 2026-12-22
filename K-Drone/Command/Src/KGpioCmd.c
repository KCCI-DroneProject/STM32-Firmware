#include "KGpioCmd.h"

#include <strings.h>

#include "main.h"

#define K_GPIO_NAME_SIZE 12

typedef struct
{
    const char *name;
    const char *label;
    GPIO_TypeDef *port;
    uint16_t pin;
    bool isOutput;
    bool writable;
} KGpioPin;

static const KGpioPin PINS[] = {
    {"led_r", "PE3", LED_R_GPIO_Port, LED_R_Pin, true, true},
    {"led_g", "PE2", LED_G_GPIO_Port, LED_G_Pin, true, true},
    {"led_b", "PE4", LED_B_GPIO_Port, LED_B_Pin, true, true},
    {"buzzer", "PD15", Buzzer_GPIO_Port, Buzzer_Pin, true, true},

    //SPI cs
    {"b270_cs", "PA15", BMI270_CS_GPIO_Port, BMI270_CS_Pin, true, false},
    {"osd_cs", "PB12", OSD_CS_GPIO_Port, OSD_CS_Pin, true, false},
    {"b088a_cs", "PD4", BMI088_AccelCS_GPIO_Port, BMI088_AccelCS_Pin, true, false},
    {"b088g_cs", "PD5", BMI088_GyroCS_GPIO_Port, BMI088_GyroCS_Pin, true, false},

    //Datardy
    {"b270_drdy", "PB7", BMI270_DRDY_GPIO_Port, BMI270_DRDY_Pin, false, false},
    {"b088a_drdy", "PC14", BMI088AccelDrdy_GPIO_Port, BMI088AccelDrdy_Pin, false, false},
    {"b088g_drdy", "PC15", BMI088GyroDrdy_GPIO_Port, BMI088GyroDrdy_Pin, false, false},
};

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

static uint8_t KGpioCmd_ReadLevel(const KGpioPin *pin)
{
    return HAL_GPIO_ReadPin(pin->port, pin->pin) == GPIO_PIN_SET ? 1 : 0;
}

static bool KGpioCmd_List(const char *args)
{
    (void)args;
    for (uint8_t i = 0; i < K_CMD_COUNT(PINS); ++i)
    {
        const KGpioPin *const pin = &PINS[i];
        KCmd_Printf("  %-10s %-4s %-3s %u\r\n", pin->name, pin->label, pin->isOutput ? "out" : "in",
                    KGpioCmd_ReadLevel(pin));
    }
    return true;
}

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
