# MicoAir743v2 핀아웃

보드 커넥터와 STM32H743 핀의 대응을 정리한 문서다. 배선할 때는 아래 그림에서 커넥터 위치를 찾고, [커넥터별 핀](#커넥터별-핀) 표에서 핀 순서를 확인한다.

## 커넥터 그림

![MicoAir743v2 커넥터](images/MicoAir743v2_Ports_Connection.jpg)

- 위쪽 사진: MCU가 있는 윗면. 아래쪽 사진: USB-C가 있는 아랫면.
- 커넥터 옆 표의 핀 순서는 그림에서 커넥터가 놓인 방향 그대로다. 세로 커넥터는 위에서 아래로, 가로 커넥터는 왼쪽에서 오른쪽으로 읽는다.

## 보드 크기

![MicoAir743v2 크기](images/MicoAir743v2_Physical_Size.jpg)

- 36 × 36 × 8mm, 고정 구멍 30.5 × 30.5mm (Φ4mm), 무게 10g

## 출처
| 자료 | 위치 | 내용 |
| --- | --- | --- |
| 그림 2장 | ArduPilot `libraries/AP_HAL_ChibiOS/hwdef/MicoAir743v2/`에서 복사 (`K-Drone/Docs/images/`) | 커넥터별 신호 이름, 보드 크기 |
| 보드 정의 | 같은 폴더 `hwdef.dat` | 신호별 MCU 핀 번호 |
| 설명 | 같은 폴더 `README.md` | UART 기본 용도, PWM 그룹, 배터리 측정 |

- 온라인: https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_HAL_ChibiOS/hwdef/MicoAir743v2
- 아래 표의 "MCU 핀"은 `hwdef.dat` 기준이다. 우리 `KCCI-Drone.ioc`도 같은 핀으로 설정되어 있다.

## 보드 요약
| 항목 | 내용 |
| --- | --- |
| MCU | STM32H743VIH6 (BGA). `.ioc`는 같은 다이의 VITx(LQFP100)로 설정 |
| 입력 전원 | VBAT 2~6S (6~27V), ESC 커넥터의 VBAT 핀으로 들어온다 |
| BEC | 5V 3A, 12V 3A. 배터리를 연결해야 출력된다 (USB만 꽂으면 꺼짐) |
| 센서 | BMI088, BMI270 (IMU), SPL06 (기압계), QMC5883L (나침반) |
| 기타 | AT7456E (아날로그 OSD), microSD, Bluetooth (UART8 내부 연결), USB-C |
| 버튼 | BOOT: 누른 채 USB를 꽂으면 DFU 모드. Bluetooth 전원 제어 겸용 |

---

## 커넥터 위치
| 면 | 위치 | 보드 실크 | 커넥터 | 핀 수 |
| --- | --- | --- | --- | --- |
| 윗면 | 위쪽 왼쪽 | ESC | [ESC 2 (M5~M10)](#esc-커넥터-2-m5m10) | 8 |
| 윗면 | 위쪽 오른쪽 | ESC | [ESC 1 (M1~M4)](#esc-커넥터-1-m1m4) | 8 |
| 윗면 | 왼쪽 위 | UART5 | [UART5](#uart-커넥터-uart1-uart4-uart5-uart6) | 4 |
| 윗면 | 왼쪽 가운데 | UART4 | [UART4](#uart-커넥터-uart1-uart4-uart5-uart6) | 4 |
| 윗면 | 왼쪽 아래 | LED BUZZER | [LED Strip / Buzzer](#led-strip--buzzer-커넥터) | 4 |
| 윗면 | 아래쪽 왼쪽 | GPS | [GPS (UART3 + I2C)](#gps-커넥터-uart3--i2c) | 6 |
| 윗면 | 아래쪽 가운데 | UART1 | [UART1](#uart-커넥터-uart1-uart4-uart5-uart6) | 4 |
| 윗면 | 아래쪽 오른쪽 | SBUS/CRSF | [UART6](#uart-커넥터-uart1-uart4-uart5-uart6) | 4 |
| 윗면 | 오른쪽 위 | VIDEO-OUT | [아날로그 VTX](#아날로그-vtx-커넥터) | 4 |
| 윗면 | 오른쪽 가운데 | SWD | [SWD 디버그](#swd-디버그-커넥터) | 4 |
| 윗면 | 오른쪽 아래 | BOOT | BOOT 버튼 | - |
| 아랫면 | 왼쪽 위 | VIDEO-IN | [FPV 카메라](#fpv-카메라-커넥터) | 3 |
| 아랫면 | 왼쪽 가운데 | | [DJI O3/O4 Air Unit](#dji-o3o4-air-unit-커넥터) | 6 |
| 아랫면 | 왼쪽 아래 | | USB-C | - |
| 아랫면 | 오른쪽 | I2C1 | [외부 I2C](#외부-i2c-커넥터) | 4 |

- 커넥터는 README 기준 SH1.0 (JST-SH 1.0mm 피치) 계열이다. DJI 커넥터는 README에 SH1.0-6P로 적혀 있고, 나머지는 사진상 같은 계열로 보인다.
- 커넥터에 꽂기 전에 GND와 전원 핀 위치를 테스터로 한 번 확인한다. 전원(5V, 12V, VBAT)을 신호 핀에 잘못 꽂으면 MCU가 손상된다.

## 커넥터별 핀
핀 순서는 그림 순서 그대로다.

### ESC 커넥터 2 (M5~M10)
윗면 위쪽 왼쪽. 그림의 왼쪽부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | M10 | PE6 | TIM15_CH2 |
| 2 | M9 | PE5 | TIM15_CH1 |
| 3 | M8 | PD13 | TIM4_CH2 |
| 4 | M7 | PD12 | TIM4_CH1 |
| 5 | M6 | PB0 | TIM3_CH3 |
| 6 | M5 | PB1 | TIM3_CH4 |
| 7 | VBAT | - | 배터리 전압 |
| 8 | GND | - | |

### ESC 커넥터 1 (M1~M4)
윗면 위쪽 오른쪽. 그림의 왼쪽부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | Curr | PC1 | ADC1_INP11, 전류 센서 입력 |
| 2 | RX7 | PE7 | UART7_RX (ESC 텔레메트리) |
| 3 | M4 | PE9 | TIM1_CH1 |
| 4 | M3 | PE11 | TIM1_CH2 |
| 5 | M2 | PE13 | TIM1_CH3 |
| 6 | M1 | PE14 | TIM1_CH4 |
| 7 | VBAT | - | 배터리 전압 |
| 8 | GND | - | |

- 4-in-1 ESC는 보통 이 커넥터 하나로 연결한다. ESC 쪽 케이블의 핀 순서가 같은지 반드시 대조한다.
- 같은 타이머의 출력은 주기(프로토콜)가 같아야 한다. 그룹: M1~4 (TIM1), M5~6 (TIM3), M7·M8·LED (TIM4), M9~10 (TIM15)
- `.ioc` 현재 설정: TIM4는 Prescaler 199, Period 2499 → 400Hz (타이머 클럭 200MHz)

### UART 커넥터 (UART1, UART4, UART5, UART6)
UART4, UART5는 윗면 왼쪽(위에서 아래로), UART1, UART6는 윗면 아래쪽(왼쪽에서 오른쪽으로). 네 커넥터의 핀 순서는 같다.

| 순서 | 그림 표기 | UART1 | UART4 | UART5 | UART6 |
| --- | --- | --- | --- | --- | --- |
| 1 | GND | - | - | - | - |
| 2 | 5V | - | - | - | - |
| 3 | TX | PA9 | PA0 | PB6 | PC6 |
| 4 | RX | PA10 | PA1 | PB5 | PC7 |

| UART | ArduPilot 기본 용도 | 비고 |
| --- | --- | --- |
| UART1 | MAVLink2 | |
| UART4 | MAVLink2 | |
| UART5 | 사용자 | |
| UART6 | RC 입력 (SBUS/CRSF) | 실크 표기는 SBUS/CRSF. ESP32 연결 후보 (`PendingItems.md` 2번) |

- 상대 장치와는 TX↔RX를 엇갈려 연결한다. (FC TX → 장치 RX, FC RX → 장치 TX)

### GPS 커넥터 (UART3 + I2C)
윗면 아래쪽 왼쪽. 그림의 왼쪽부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | GND | - | |
| 2 | 5V | - | |
| 3 | TX3 | PD8 | USART3_TX |
| 4 | RX3 | PD9 | USART3_RX |
| 5 | SCL | PB8 (추정) | I2C1_SCL |
| 6 | SDA | PB9 (추정) | I2C1_SDA |

### 외부 I2C 커넥터
아랫면 오른쪽. 그림의 위부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | SDA1 | PB9 (추정) | I2C1_SDA |
| 2 | SCL1 | PB8 (추정) | I2C1_SCL |
| 3 | 5V | - | 전원만 5V다. 레벨 시프터가 VIN 레벨로 신호를 올리는 모듈(예: Pololu VL53L8CX 캐리어)은 신호가 5V가 되므로 주의 |
| 4 | GND | - | |

- 외부 커넥터가 I2C1인 근거: `hwdef.dat`의 `I2C_ORDER I2C2 I2C1`에서 0번 버스가 I2C2이고, 보드 내부 기압계가 `BARO SPL06 I2C:0:0x77`로 0번 버스에 있다. 따라서 I2C2(PB10/PB11)는 내부 버스로 본다.
- 확인 필요: 커넥터 핀과 PB8/PB9 사이를 테스터로 확인하기 전까지는 추정이다.

### LED Strip / Buzzer 커넥터
윗면 왼쪽 아래. 그림의 위부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | GND | - | |
| 2 | 5V | - | |
| 3 | LED | PD14 | TIM4_CH3 (WS2812 등 LED 스트립, ArduPilot PWM11) |
| 4 | Buzz- | PD15 | GPIO 출력. 외부 부저를 5V와 Buzz- 사이에 연결 (High = 부저 켜짐) |

- 보드에 부저가 없다. 외부 부저를 달아야 소리가 난다. (`gpio set buzzer`로 확인)
- 부저: 능동(active) 5V 부저의 +를 5V, -를 Buzz-에 연결한다. ArduPilot도 PD15를 켜고 끄기만 한다.

### DJI O3/O4 Air Unit 커넥터
아랫면 왼쪽 가운데. 그림의 위부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | 12V | - | README에는 9V로 적혀 있다. 연결 전에 전압을 잰다 |
| 2 | GND | - | |
| 3 | Tx2 | PA2 | USART2_TX |
| 4 | Rx2 | PA3 | USART2_RX |
| 5 | GND | - | |
| 6 | RX6 | PC7 | USART6_RX (UART6 커넥터와 같은 핀) |

- 1번 핀이 12V(또는 9V)라서 5V 장치를 꽂으면 안 된다.

### 아날로그 VTX 커넥터
윗면 오른쪽 위 (실크 VIDEO-OUT). 그림의 위부터:

| 순서 | 그림 표기 | MCU 핀 | 기능 |
| --- | --- | --- | --- |
| 1 | TX2 | PA2 | USART2_TX (DJI 커넥터와 같은 핀) |
| 2 | VIDEO_OUT | - | OSD를 거친 영상 출력 |
| 3 | GND | - | |
| 4 | 12V | - | |

### FPV 카메라 커넥터
아랫면 왼쪽 위 (실크 VIDEO-IN). 그림의 위부터:

| 순서 | 그림 표기 | 기능 |
| --- | --- | --- |
| 1 | 12V | |
| 2 | GND | |
| 3 | VIDEO_IN | AT7456E OSD로 들어가는 영상 입력 |

### SWD 디버그 커넥터
윗면 오른쪽 가운데. 그림의 위부터:

| 순서 | 그림 표기 | MCU 핀 | ST-Link 연결 |
| --- | --- | --- | --- |
| 1 | SWCLK | PA14 | SWCLK |
| 2 | SWDIO | PA13 | SWDIO |
| 3 | GND | - | GND |
| 4 | 3V3 | - | 3.3V 감지(VAPP/VREF). 보드는 USB나 배터리로 따로 전원을 넣는다 |

### USB-C
아랫면 왼쪽 아래.

| 신호 | MCU 핀 |
| --- | --- |
| D- | PA11 (USB_OTG_FS_DM) |
| D+ | PA12 (USB_OTG_FS_DP) |

---

## 보드 내부 연결 (커넥터 없음)

### SPI 장치
| 장치 | SPI | SCK | MISO | MOSI | CS | DRDY |
| --- | --- | --- | --- | --- | --- | --- |
| AT7456E (OSD) | SPI1 | PA5 | PA6 | PA7 | PB12 | - |
| BMI088 가속도 | SPI2 | PD3 | PC2 | PC3 | PD4 | PC14 |
| BMI088 자이로 | SPI2 | PD3 | PC2 | PC3 | PD5 | PC15 |
| BMI270 | SPI3 | PB3 | PB4 | PD6 | PA15 | PB7 |

- ArduPilot 설정: 모두 SPI 모드 3, 최대 10MHz (AT7456E는 모드 0)
- 센서 장착 방향 (ArduPilot): BMI088 `ROLL_180_YAW_270`, BMI270 `ROLL_180`

### I2C 장치 (I2C2, PB10 SCL / PB11 SDA, 내부 버스로 추정)
| 장치 | 7비트 주소 |
| --- | --- |
| SPL06 (기압계) | `0x77` |
| QMC5883L (나침반) | `0x0D` |

### 그 밖의 내부 핀
| 기능 | MCU 핀 | 비고 |
| --- | --- | --- |
| LED 빨강 / 초록 / 파랑 | PE3 / PE2 / PE4 | active-low (0 = 켜짐, `gpio set`으로 확인) |
| 배터리 전압 | PC0 (ADC1_INP10) | ArduPilot 배율 21.12 |
| 배터리 전류 | PC1 (ADC1_INP11) | ESC 커넥터 1의 Curr. MicoAir AM32-4IN1-55A 사양 12.75mV/A = 78.4 A/V (ArduPilot 보드 기본값 40.2) |
| microSD | PC12 CK, PD2 CMD, PC8~PC11 D0~D3 | SDMMC1. DMA 제약은 `PendingItems.md` 1번 |
| Bluetooth | PE1 TX, PE0 RX | UART8 |
| HSE 크리스털 | PH0, PH1 | 8MHz |

---

## 참고: 플래시 배치 (ArduPilot)
| 영역 | 주소 | 내용 |
| --- | --- | --- |
| 섹터 0 | `0x08000000` (128KB) | ArduPilot 부트로더. 우리 펌웨어를 DFU로 쓰면 여기가 덮어써진다 |
| 섹터 1~ | `0x08020000` | ArduPilot 펌웨어 |
| 섹터 14~15 | | ArduPilot 파라미터 저장 (`STORAGE_FLASH_PAGE 14`) |

- 우리 펌웨어가 128KB를 넘으면 섹터 1(ArduPilot 본체)도 지워진다. 그 뒤 ArduPilot으로 되돌리려면 부트로더와 펌웨어를 모두 다시 써야 한다.
