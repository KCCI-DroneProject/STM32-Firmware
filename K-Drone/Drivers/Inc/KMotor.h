#pragma once

typedef enum
{
    K_MOTOR_1 = 0,
    K_MOTOR_2,
    K_MOTOR_3,
    K_MOTOR_4,
    K_MOTOR_COUNT
} KMotorId;

#define K_MOTOR_MIN_THROTTLE 48U
#define K_MOTOR_MAX_THROTTLE 2047U

typedef enum
{
    K_MOTOR_TRY_OK,
    K_MOTOR_TRY_BUSY,    // CLI가 뮤텍스를 잡고 있다. 다음 주기에 다시 부른다
    K_MOTOR_TRY_REJECTED // 상태나 값이 맞지 않는다
} KMotorTryResult;

/* 태스크에서만 호출한다. 속도는 RPM이 아닌 DShot 요청값(정지 0, 구동 48~2047)이다.
 * SetSpeed는 기본 시험 시간, Run은 지정 시간 동안 해당 모터만 갱신한다. */
bool KMotor_SetSpeed(KMotorId motor, uint16_t throttle);
bool KMotor_Run(KMotorId motor, uint16_t throttle, uint32_t durationMs);
bool KMotor_GetSpeed(KMotorId motor, uint16_t *throttle);
bool KMotor_Stop(KMotorId motor);
bool KMotor_StopAll(void);
/* M1~M4의 요청값과 유지 시간을 한 번에 갱신한다. */
bool KMotor_SetOutputs(const uint16_t outputs[K_MOTOR_COUNT], uint32_t durationMs);
/* 연속 시험은 준비 중에도 주기적으로 갱신해야 한다. */
bool KMotor_Arm(void);
bool KMotor_Drive(uint16_t throttle, bool *running);
/* M1~M4 순서로 갱신한다. 준비 중에는 모두 아이들 값만 허용하며 개별 정지는 유지된다. */
bool KMotor_DriveOutputs(const uint16_t outputs[K_MOTOR_COUNT], bool *running);
/* 뮤텍스를 만든다. KApp_Init에서 다른 초기화가 끝난 뒤 부른다. 부르기 전에는 모든 명령을 거부한다. */
void KMotor_Init(void);
/* 비행 태스크에서 1ms마다 부른다. 2ms마다 DShot 프레임을 보내고 타임아웃·시험 종료를 확인한다. 블로킹하지 않는다. */
void KMotor_Update(void);

/* 비행 시동용. FlightTask에서 부르며 뮤텍스를 기다리지 않고 블로킹 정지도 하지 않는다.
 * TryArm: 정지 상태에서만 연속 모드를 시작한다. 모터가 CLI 시험 중이면 REJECTED (시험은 계속된다).
 * TryDriveOutputs: KMotor_DriveOutputs와 같이 검사하고, REJECTED면 정지를 시작한다.
 * RequestStop: 정지를 시작한다. 뮤텍스를 못 잡으면 false이고 다음 주기에 다시 부른다. */
KMotorTryResult KMotor_TryArm(void);
KMotorTryResult KMotor_TryDriveOutputs(const uint16_t outputs[K_MOTOR_COUNT], bool *running);
bool KMotor_RequestStop(void);
