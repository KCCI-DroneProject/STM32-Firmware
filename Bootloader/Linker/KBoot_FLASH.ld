/* 부트로더의 메모리 범위와 섹션 배치 */
ENTRY(Reset_Handler)

MEMORY
{
    /* 리셋 후 하드웨어가 읽는 주소. 섹터 1개(128K)를 넘으면 링크 오류가 난다. */
    FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
}

/* 스택은 DTCM 끝에서 아래로 자란다. 벡터 테이블의 첫 번째 값(MSP)이 된다. */
_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);
_Min_Stack_Size = 0x400;

SECTIONS
{
    /* 리셋 후 하드웨어가 시작 주소에서 바로 읽으므로 맨 앞에 둔다. */
    .isr_vector :
    {
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } >FLASH

    .text :
    {
        *(.text*)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
    } >FLASH

    .rodata :
    {
        *(.rodata*)
        *(.eh_frame*)
        . = ALIGN(4);
    } >FLASH

    .ARM.exidx (READONLY) :
    {
        *(.ARM.extab* .ARM.exidx*)
        . = ALIGN(4);
    } >FLASH

    /* 스타트업이 부르는 __libc_init_array가 이 심볼들을 쓴다. READONLY가 없으면 RWX 경고가 난다. */
    .init_array (READONLY) :
    {
        __preinit_array_start = .;
        KEEP(*(.preinit_array*))
        __preinit_array_end = .;
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        __init_array_end = .;
        . = ALIGN(4);
    } >FLASH

    /* 실행할 때는 RAM에 있고, 초기값은 FLASH에 저장한다. 스타트업이 _sidata에서 _sdata로 복사한다. */
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } >DTCMRAM AT> FLASH
    _sidata = LOADADDR(.data);

    /* 스타트업이 _sbss부터 _ebss까지 0으로 채운다. */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } >DTCMRAM

    /* 변수를 놓고 남은 RAM이 최소 스택보다 작으면 링크 오류를 낸다. */
    .stack_check (NOLOAD) :
    {
        . = ALIGN(8);
        . = . + _Min_Stack_Size;
    } >DTCMRAM
}
