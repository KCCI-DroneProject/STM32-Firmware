/* 테스트 앱의 메모리 범위. 섹션 배치는 KSections.ld가 정한다. */
MEMORY
{
    /* 부트로더의 K_APP_ADDRESS, K_APP_SIZE와 같아야 한다. */
    FLASH   (rx)  : ORIGIN = 0x08040000, LENGTH = 768K
    DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
}
