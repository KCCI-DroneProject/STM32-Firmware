/* CubeMX 기본 스크립트가 정의한 RAM(AXI SRAM)을 사용한다. */
SECTIONS
{
    .motor_dma (NOLOAD) : { *(.motor_dma) } >RAM
}
