#pragma once

/* 재부팅해서 USB 펌웨어 업로드(DFU) 모드로 들어간다. 돌아오지 않는다. 모터를 먼저 멈추고 호출한다. */
void KDfu_Reboot(void);

/* KDfu_Reboot()로 재부팅했으면 DFU 모드로 들어간다. main()에서 다른 초기화보다 먼저 호출한다. */
void KDfu_EnterIfRequested(void);
