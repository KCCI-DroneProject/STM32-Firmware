/* 부트로더의 메모리 범위. 섹션 배치는 KSections.ld가 정한다. */
MEMORY
{
    /* 리셋 후 하드웨어가 읽는 주소. 섹터 1개(128K)를 넘으면 링크 오류가 난다. */
    FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
}
