# 펌웨어 보류 항목과 주의사항

하드웨어 설정, 드라이버, 비행 제어에서 아직 처리하지 않은 것과 그 이유, 처리할 시점, 시험할 때 주의할 점을 모은다.

| 항목 | 상태 | 먼저 해야 하는 시점 |
| --- | --- | --- |
| [1. DTCM과 DMA 버퍼 배치 (링커 수정)](#1-dtcm과-dma-버퍼-배치-링커-수정) | 보류 | SD 카드나 DMA를 실제로 쓰기 전 |
| [2. ESP32 연결 UART (수동 조종 입력)](#2-esp32-연결-uart-수동-조종-입력) | 보류 | ESP32 펌웨어와 통신 형식을 정할 때 |
| [3. USB 초기화 호출 (`MX_USB_DEVICE_Init`)](#3-usb-초기화-호출-mx_usb_device_init) | 보류 | USB(가상 COM 포트)를 처음 쓰기 전 |
| [4. IMU 센서 (BMI088, BMI270)](#4-imu-센서-bmi088-bmi270) | 드라이버·필터·뮤텍스 완료, 일부 보류 | 첫 비행 전 (수평 보정) |
| [5. 자세 제어기 적분 (I항)](#5-자세-제어기-적분-i항) | 계산만 확인, 대책 보류 | 시동·안전 로직을 만들 때 |

---

## 1. DTCM과 DMA 버퍼 배치 (링커 수정)

### 문제 요약
- CubeMX가 생성한 `STM32H743xx_FLASH.ld`는 `.data`, `.bss`, 힙과 스택을 모두 **DTCMRAM**(`0x20000000`, 128KB)에 둔다.
- STM32H743의 DMA1/DMA2, SDMMC IDMA, BDMA는 **DTCM에 접근할 수 없다**. DTCM은 CPU 전용 통로로만 연결된다.
- 따라서 지금 구조에서는 전역 변수, 지역 변수, FreeRTOS 힙(`ucHeap`) 어디에 버퍼를 두어도 DMA로 주고받을 수 없다. 대개 명확한 오류 없이 데이터가 오지 않거나 버스 오류가 난다.

### 메모리 구성 (STM32H743)
| 영역 | 주소 | 크기 | 접근 가능한 마스터 |
| --- | --- | --- | --- |
| ITCMRAM | `0x00000000` | 64KB | CPU (명령어용) |
| DTCMRAM | `0x20000000` | 128KB | CPU, MDMA |
| RAM (AXI SRAM, D1) | `0x24000000` | 512KB | CPU, DMA1/2, MDMA, SDMMC1 IDMA |
| RAM_D2 (SRAM1~3) | `0x30000000` | 288KB | CPU, DMA1/2 |
| RAM_D3 (SRAM4) | `0x38000000` | 64KB | CPU, BDMA |

### 영향을 받는 기능
| 기능 | 영향 |
| --- | --- |
| SDMMC1 + FATFS | IDMA를 항상 쓴다. `FATFS`, `FIL` 객체와 파일 버퍼가 DTCM에 있으면 `f_mount()`, `f_write()`가 실패한다. **SD 카드를 쓰기 전에 반드시 해결해야 한다** |
| UART / SPI / ADC DMA | DMA 버퍼가 DTCM에 있으면 동작하지 않는다. 현재는 DMA 없이 인터럽트(UART)와 Injected 폴링(ADC)으로 시작한다 |
| USB OTG_FS | FS 코어는 DMA를 쓰지 않아 영향이 없다 |

### 링커 파일을 직접 고치면 안 되는 이유
CubeMX에서 Generate할 때마다 아래 파일이 다시 만들어진다. (2026-12-09 Generate 시각으로 확인)

| 파일 | Generate 시 |
| --- | --- |
| `STM32H743xx_FLASH.ld` | 재생성된다 |
| `cmake/gcc-arm-none-eabi.cmake` (`-T STM32H743xx_FLASH.ld` 지정) | 재생성된다 |
| `cmake/stm32cubemx/CMakeLists.txt` | 재생성된다 |
| 루트 `CMakeLists.txt` | 재생성되지 않는다 |

CubeMX에서도 섹션 배치를 바꿀 수 없다. Linker Settings는 힙과 스택 크기만 다룬다. ioc에 `MEMORYMAP` 구성요소(`CurAppReg`)가 있지만, CubeMX 6.18 + STM32H743에서는 System Core 목록에 설정 화면이 나타나지 않는다. (2026-12-10 확인)

### 수정 계획
1. `STM32H743xx_FLASH.ld`를 복사해 별도 파일(예: `KDrone_FLASH.ld`)을 만든다.
2. 새 파일에서 아래 섹션의 배치를 `>DTCMRAM`에서 `>RAM`으로 바꾼다. `.data`와 `.tdata`는 `>RAM AT> FLASH`로 바꾼다.
   - `.data`, `.tdata`, `.tbss`, `.bss`
   - `._user_heap_stack`의 힙 부분
3. 메인 스택(`_estack`)은 DTCM 끝에 그대로 둔다. 인터럽트 핸들러가 쓰는 스택으로, CPU만 접근한다.
4. 루트 `CMakeLists.txt`에서 toolchain 파일이 넣은 링커 경로만 바꾼다. `-T`를 하나 더 추가하면 MEMORY 영역이 중복되어 링크 오류가 나므로 경로를 치환한다.
   ```cmake
   # CubeMX가 재생성하는 링커 스크립트 대신, DMA 접근을 위해 .data/.bss를 AXI SRAM에 둔 스크립트를 쓴다
   string(REPLACE "STM32H743xx_FLASH.ld" "KDrone_FLASH.ld" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
   ```
5. 제어 루프에서 매우 빠른 접근이 필요한 변수가 생기면 그때 `.dtcm` 섹션을 추가하고 `__attribute__((section(".dtcm")))`로 따로 둔다.

### 수정 후 주의할 점
- CubeMX의 Project Manager → Linker Settings에서 힙이나 스택 크기를 바꾸면 새 파일에는 반영되지 않는다. `KDrone_FLASH.ld`의 `_Min_Heap_Size`, `_Min_Stack_Size`를 직접 맞춘다. (현재 0x200 / 0x400)
- FreeRTOS 힙(`configTOTAL_HEAP_SIZE` = 15360)은 `.bss`의 `ucHeap`이므로 수정 후 AXI SRAM으로 함께 옮겨진다. 태스크 스택도 DMA 접근이 가능해진다.
- 지금은 DCache가 꺼져 있어 캐시 일관성 문제는 없다. DCache를 켜면 DMA 버퍼 영역을 MPU로 non-cacheable로 지정하거나 캐시 clean/invalidate를 해야 한다.

### 수정 후 확인 항목
- [ ] 빌드 후 `.map` 파일에서 `.data`, `.bss`, `ucHeap`의 주소가 `0x24xxxxxx`인지 확인한다.
- [ ] `_estack`이 `0x20020000`(DTCM 끝)인지 확인한다.
- [ ] 보드에서 기존 기능(로그, FreeRTOS 태스크)이 그대로 동작하는지 확인한다.
- [ ] SD 카드에서 `f_mount()`, `f_open()`, `f_write()`가 성공하는지 확인한다.
- [ ] CubeMX에서 Generate한 뒤에도 빌드에 `KDrone_FLASH.ld`가 쓰이는지 확인한다.

---

## 2. ESP32 연결 UART (수동 조종 입력)

### 결정된 것
- 조종기와 RC 수신기는 쓰지 않는다. 수동 조종 입력은 **ESP32와 UART로 직결**해서 받는다.
  ```
  지상(Pi5 / Jetson UI) ──무선──> ESP32 ──UART──> STM32(FC)
  ```
- ESP32는 **USART6 (PC6 TX / PC7 RX)**에 연결한다. CLI는 UART 대신 USB(C타입)를 사용한다.
- ESP32가 RC 수신기 자리를 대신하므로 CRSF, SBUS 같은 RC 전용 프로토콜을 따를 필요는 없다.

### 정해야 할 것
| 항목 | 선택지 | 메모 |
| --- | --- | --- |
| 통신 형식 | MAVLink 또는 자체 프레임 | 지상 프로그램이 MAVLink를 쓰면 ESP32는 바이트를 그대로 전달만 하면 되고, FC는 `MANUAL_CONTROL`과 `HEARTBEAT`를 받는다. 자체 프레임이면 헤더, 타입, 길이, 데이터, CRC16 구조로 설계한다 |
| 지상 → ESP32 무선 방식 | ESP-NOW, Wi-Fi UDP, Pi5 서버 경유 등 | 지연 시간에 따라 페일세이프 타임아웃 값이 달라진다 |
| 페일세이프 타임아웃과 동작 | 예: 200ms 동안 유효 프레임이 없으면 착륙 또는 모터 정지 | 팀에서 결정한다 |

### 형식과 무관하게 반드시 필요한 것
- **CRC 검사**: 깨진 조종 값이 모터 출력으로 들어가지 않게 한다.
- **FC 페일세이프**: 유효한 조종 프레임이 타임아웃 동안 없으면 페일세이프로 들어간다.
- **ESP32 동작**: 지상과의 무선 링크가 끊기면 마지막 값을 반복해서 보내지 말고 **전송을 멈춘다**. 그래야 FC가 링크 끊김을 알 수 있다.
- **조종 입력 우선 처리**: 텔레메트리와 같은 포트를 쓰더라도 조종 프레임 처리가 밀리지 않게 한다.

### 권장 UART 설정 (CubeMX)
현재 ioc에는 USART6가 Asynchronous 모드로만 켜져 있고 나머지는 기본값이다.

| 항목 | 값 |
| --- | --- |
| Mode | Asynchronous, Hardware Flow Control Disable |
| Baud Rate | 115200 (조종 50~100Hz와 기본 텔레메트리에 충분) |
| Word Length / Parity / Stop | 8 Bits / None / 1 |
| Data Direction | Receive and Transmit |
| Advanced: 모든 Inversion | Disable |
| Advanced: Overrun | Disable (오버런 때 HAL이 수신을 멈추지 않게 한다) |
| GPIO | RX Pull-up, TX No pull, Speed Low |
| NVIC | global interrupt 켬, 우선순위 5 (FreeRTOS API 호출 가능 범위) |

- 수신은 `HAL_UARTEx_ReceiveToIdle_IT()`로 받고, IDLE을 프레임 경계로 쓴다.
- `HAL_UART_ErrorCallback()`에서 수신을 다시 시작한다.
- 보레이트를 460800 이상으로 올리려면 DMA 수신으로 바꾸는 것이 좋다. 인터럽트 방식은 바이트마다 인터럽트가 걸린다. DMA를 쓰려면 [1. DTCM과 DMA 버퍼 배치](#1-dtcm과-dma-버퍼-배치-링커-수정)를 먼저 해결해야 한다.

### 배선
| ESP32 | STM32 보드 |
| --- | --- |
| TX | PC7 (USART6 RX) |
| RX | PC6 (USART6 TX) |
| GND | GND (공통 접지 필수) |

- 둘 다 3.3V 로직이라 레벨 변환은 필요 없다.
- ESP32 전원을 보드 패드에서 받으려면 패드 전압과 공급 가능 전류를 확인한다. ESP32는 Wi-Fi 송신 시 순간적으로 수백 mA를 쓴다.

### 확인 항목
- [ ] 통신 형식을 정하고 이 문서를 갱신한다.
- [ ] CubeMX에서 위 권장 설정을 적용한다.
- [ ] ESP32 → STM32 루프백 또는 실제 프레임 수신을 확인한다.
- [ ] ESP32 전원을 끊거나 무선 링크를 끊었을 때 FC가 타임아웃 안에 페일세이프로 들어가는지 확인한다.

---

## 3. USB 초기화 호출 (`MX_USB_DEVICE_Init`)

### 문제 요약
- CubeMX는 FreeRTOS와 USB_DEVICE를 함께 쓰면 `MX_USB_DEVICE_Init()` 호출을 **첫 번째 태스크 함수 안에** 생성한다.
- 우리 AppTask는 Code Generation Option이 **As weak**라서, 이 호출이 `Core/Src/freertos.c`의 `__weak void KApp_Task()` 안에 생성된다.
- 실제로 실행되는 것은 `K-Drone/App/Src/KApp.c`의 `KApp_Task()`이므로 생성된 호출은 실행되지 않는다. `KApp_Task()`에서 직접 호출하지 않으면 빌드는 되지만 USB가 PC에 인식되지 않는다. (2026-12-21 호출 추가)

### 적용한 방법
`KApp_Task()`에서 제어 루프에 들어가기 전에 `KUsb_Init()`을 호출하고, 그 안에서 `MX_USB_DEVICE_Init()`을 부른다. Release 빌드에서는 호출하지 않는다. `freertos.c`의 weak 함수 본문은 USER CODE 블록 밖이라 고쳐도 Generate 때 덮어써지므로 건드리지 않는다.

- USB 스택은 FreeRTOS가 동작하는 중에 초기화되어야 하므로 `main()`의 `KApp_Init()`(스케줄러 시작 전)이 아니라 태스크 안에서 호출한다.
- 나중에 CubeMX에서 태스크를 추가하거나 순서를 바꾸면 `MX_USB_DEVICE_Init()`이 다른 태스크 함수로 옮겨갈 수 있다. Generate 후 `freertos.c`에서 위치를 확인하고, 두 번 호출되지 않게 한다.

### 확인 항목
- [ ] `KApp_Task()`에 호출을 추가하고 빌드한다.
- [ ] 보드를 PC에 연결해 장치 관리자에 COM 포트가 나타나는지 확인한다.
- [ ] `CDC_Transmit_FS()`로 보낸 문자열이 터미널에 보이는지 확인한다.

---

## 4. IMU 센서 (BMI088, BMI270)

### 현재 상태 (2026-12-23)
- `K-Drone/Drivers/Src/KImu.c`에서 두 IMU를 초기화하고, `KImu_Read()`로 부를 때마다 한 번씩 레지스터를 읽는다.
  - BMI088은 SPI2, BMI270은 SPI3에 연결되어 있다.
  - 값은 기체 좌표계(앞 x, 오른쪽 y, 아래 z)로 바꿔서 돌려준다. 단위는 m/s², rad/s다.
- 보드에서 확인한 것: 두 IMU 모두 초기화에 성공한다. 정지 상태와 회전 상태 모두 두 IMU의 값이 같은 부호, 같은 크기로 나온다(축 방향, 스케일 확인).
- CLI 명령: `imu read`는 값을 한 번 읽는다. `imu stat`은 3초마다 평균과 표준편차를 출력하고, 아무 키나 누르면 멈춘다.

### 센서 설정
| 센서 | 가속도 | 자이로 | 장착 방향 (ArduPilot hwdef) |
| --- | --- | --- | --- |
| BMI088 | ±24g, 1600Hz, LPF 약 234Hz | ±2000dps, 2000Hz, **LPF 230Hz** | `ROTATION_ROLL_180_YAW_270` |
| BMI270 | ±16g, 1600Hz, LPF 약 188Hz | ±2000dps, 3200Hz, LPF 751Hz | `ROTATION_ROLL_180` |

- BMI088 자이로 필터만 ArduPilot(532Hz)과 다르게 230Hz로 둔다.
  - 이 보드는 정지 상태에서도 BMI088 자이로에 230Hz 이상 대역의 간섭이 들어온다.
  - 532Hz로 두면 노이즈가 데이터시트 계산값의 약 10배다.
  - 아래는 USB 전원만 연결하고 책상에 정지한 상태에서 `imu stat`으로 측정한 표준편차다.

| BMI088 자이로 필터 | std (mrad/s) | 데이터시트 계산값 |
| --- | --- | --- |
| 532Hz | 59~82 | 약 7 |
| 230Hz | 8~11 | 약 4.6 |
| 47Hz | 1~2 | 약 2.1 |

- 필터를 낮출 때 노이즈가 대역폭의 제곱근보다 훨씬 크게 줄었다. 그래서 센서 고유 노이즈가 아니라 고주파 간섭으로 본다.
- 간섭원(전원 노이즈인지 BMI088 자체 특성인지)은 확인하지 못했다. 같은 조건에서 BMI270 자이로는 약 4 mrad/s로 데이터시트 값과 같다.

### 드라이버에서 주의할 점
- **SPI 모드 전환:** BMI088 가속도와 BMI270은 전원을 켜거나 리셋하면 I2C 모드로 시작한다. CS 상승 에지를 한 번 받아야 SPI 모드가 되므로, 리셋 전후의 첫 읽기는 결과를 버린다.
- **버리는 바이트:** BMI088 가속도와 BMI270은 SPI로 읽을 때 주소 다음에 의미 없는 바이트가 1개 더 온다. BMI088 자이로는 이 바이트가 없다.
- **BMI088 가속도 전원 설정(`ACC_PWR_CONF`, `ACC_PWR_CTRL`):** 쓴 직후 바로 읽으면 이전 값이 나온다. 그래서 쓰고 5ms 기다린 뒤 확인한다. 바로 읽어서 확인하던 처음 코드는 보드에서 초기화에 실패했다.
- **BMI270 설정 파일:** BMI270은 전원을 켤 때마다 Bosch 설정 파일(328바이트, maximum FIFO 버전, BSD-3)을 올려야 측정을 시작한다. 업로드에 실패하면 리셋부터 최대 5번 다시 시도한다.

### 보류한 것
| 항목 | 지금 | 해야 하는 시점 |
| --- | --- | --- |
| 읽는 방식 | 비행 태스크(`KFlight_Task`)가 1ms 고정 주기로 BMI270 레지스터를 한 번 읽음. 센서 출력(2000Hz)의 절반을 버리므로 500~1000Hz 성분이 겹쳐 들어온다(앨리어싱). 230Hz 필터 덕분에 영향은 작다 | 제어 태스크를 만들 때 FIFO로 바꾼다. 필요하면 DRDY 인터럽트(PC15, PB7, CubeMX에 EXTI로 설정됨)를 함께 쓴다 |
| 초기화 실패 처리 | 실패해도 로그만 남기고 계속 실행한다. CLI로 원인을 보기 위해서다. 시동은 `KArming`이 막는다 (정지 보정 전이거나 IMU 읽기가 실패하면 거부) | 해결됨 |
| 캘리브레이션 | 자이로 오프셋은 비행 태스크 시작 때 1초 정지 보정으로 잡는다(움직이면 다시 시도). 가속도 오프셋은 없음. 정지 상태 가속도 크기 오차는 BMI088 -0.3%, BMI270 +1.7%이고, 두 센서의 기울기 차이는 약 120 mm/s²다. 모두 데이터시트 허용치 안이다 | 첫 비행 전 (가속도 수평 보정) |
| BMI270 SPI 속도 | 초기화도 10MHz로 한다. ArduPilot은 초기화만 1MHz로 하지만, 우리 보드에서는 10MHz로도 성공했다 | 설정 파일 업로드 실패가 반복될 때 CubeMX에서 SPI3 속도를 낮춘다 |

### Release 빌드에서 주의할 점
- `KLOG_*`가 Release에서는 제거되므로 IMU 초기화 실패가 보이지 않는다. 위의 초기화 실패 처리를 먼저 해야 한다.

### 확인 항목
- [x] 두 IMU 초기화 성공 (부팅 로그 `BMI088 ready, BMI270 ready`)
- [x] 정지, 기울기, 회전에서 두 IMU의 축 방향, 부호, 스케일 일치
- [x] BMI088 자이로 노이즈 측정과 필터 결정
- [x] 프롭을 빼고 모터를 돌린 상태에서 `imu stat` (모터 진동, ESC 전원 노이즈). 진동은 20Hz 저역통과 필터로 거른다 (Confluence 트러블슈팅 문서)
- [ ] 배터리 전원에서 BMI088 자이로 노이즈 재측정 (간섭원 구분)
- [ ] 온도에 따른 자이로 오프셋 변화

---

## 5. 자세 제어기 적분 (I항)

### 현재 상태 (2026-12-27)
- `KAttitudeControl`(자세 오차 P → 각속도 PID → Quad X 믹서)은 해제 상태에서는 계산만 하고, `ctrl arm`으로 시동한 동안에만 모터로 보낸다(2026-12-28). `ctrl throttle <0-50>`, `ctrl stream`으로 확인한다.
- 적분은 스로틀이 0일 때만 비운다. 시동 상태에서 스로틀 0이면 모두 아이들로 돌고 적분을 비운다. 적분 상한은 0.5(ArduPilot `ATC_RAT_*_IMAX` 기본값)다.

### 관찰한 현상
기체를 받침에 가만히 두고 `ctrl throttle 30`으로 계산만 했을 때, pitch 축 출력 `P`가 10초 동안 -48에서 -116(DShot 값)까지 계속 커졌다.

| 항목 | 값 |
| --- | --- |
| 그때 pitch | 약 +0.7° (기수가 조금 올라감) |
| 각속도 목표 | 4.5(각도 P) × 0.0122 rad = 0.055 rad/s |
| 10초 동안 쌓인 적분 | 0.135(I) × 0.055 × 10 = 0.074 |
| DShot 값으로 | 0.074 × 0.5(믹서) × 1899 ≈ 70 → 관측한 증가량(68)과 같다 |
| 그대로 두면 | 적분 상한 0.5 → 약 475까지 커진다 |

### 원인
1. **수평 기준이 없다.** 받침과 센서가 붙은 각도 때문에 0.7°가 생긴다. 제어기는 이것을 기울기로 보고 계속 고치려 하고, 기체가 바닥에 있어 실제로 움직이지 않으니 오차가 사라지지 않아 적분이 계속 쌓인다.
2. **바닥에서도 적분한다.** 스로틀이 0보다 크면 이륙 전에도 적분한다. 시동 후 바닥에서 몇 초만 기다려도 적분이 쌓여, 이륙하는 순간 한쪽으로 기울어진다.

### yaw 적분은 정상이다
- 기체를 113°(1.97 rad) 돌린 뒤 멈추면 `Y`가 약 -34 남는다. 회전 속도 오차를 적분한 값은 돌아간 각도와 같아서 0.018 × 1.97 × 0.5 × 1899 ≈ 34다.
- 원래 방향으로 조금 되돌아가려는 힘이며 ArduPilot도 같다. 조종 입력으로 yaw를 돌릴 때는 목표 회전 속도가 함께 바뀌므로 문제가 되지 않는다.

### 대책 (보류)
| 대책 | 내용 | 시점 |
| --- | --- | --- |
| 수평 보정 | 기체를 수평에 두고 가속도 기준 roll/pitch 오프셋을 저장해 자세에서 뺀다 (ArduPilot `AHRS_TRIM`) | 첫 비행 전 |
| 이륙 전 적분 정지 | 시동 후 이륙했다고 판단하기 전(스로틀이 제자리 비행 값보다 낮은 동안)에는 적분을 멈추거나 비운다. ArduPilot도 착지 상태에서는 적분을 제한한다 | 시동·안전 로직을 만들 때 |
| 출력 포화 처리 | 지금은 0~1을 넘는 모터 출력을 자르기만 한다 (`KAttitudeControl.c`의 `TODO`). 포화 중에는 적분도 멈춰야 한다 | 테더 시험 전 |

### 확인 항목
- [x] roll, pitch, yaw 축의 부호 (손으로 기울이고 돌려서 `R`, `P`, `Y` 확인)
- [x] 축별 출력과 M1~M4 값이 믹서 식과 일치
- [ ] 수평 보정 후 받침 위에서 `P`, `R`이 쌓이지 않는지
- [ ] 이륙 전 적분 정지 후 시동 상태로 바닥에서 기다려도 `P`, `R`이 0 근처인지
