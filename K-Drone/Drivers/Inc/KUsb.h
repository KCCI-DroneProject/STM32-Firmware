#pragma once

/* 보드의 USB(C타입) 포트를 PC에 가상 COM 포트로 연결한다. 태스크에서 한 번만 호출한다. */
void KUsb_Init(void);

/* PC에서 터미널이 포트를 열었는지 확인한다. (DTR 신호를 보내지 않는 터미널은 열린 것으로 보지 않는다) */
bool KUsb_IsOpen(void);

/* 받은 데이터가 있으면 1바이트를 꺼낸다. 없으면 기다리지 않고 false를 반환한다. */
bool KUsb_Read(uint8_t *data);

/* 앞 전송이 끝나기를 기다렸다가 보낸다. 보호 장치가 없으므로 KApp_Task에서만 호출한다. */
bool KUsb_Write(const uint8_t *data, uint16_t size);

/* 아래는 usbd_cdc_if.c의 USB 콜백(ISR)에서만 호출한다. */
void KUsb_OnReceive(const uint8_t *data, uint32_t size);
void KUsb_OnPortOpen(bool open);
