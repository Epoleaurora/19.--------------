/**
 * 电机位置模式测试 — 上电自动来回转
 *
 * 纯电机测试, 不依赖 MaixCam / 视觉
 *
 * 逻辑:
 *   使能电机
 *   → 正转 1 圈 (3200 脉冲 @ 16细分)
 *   → 等 2 秒
 *   → 反转 1 圈 (-3200 脉冲)
 *   → 等 2 秒
 *   → 循环
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdbool.h>

void board_init(void);
void delay_ms(int32_t ms);

/* Emm_V5 位置模式函数 */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF);
void Emm_V5_Set_QPos_Params(uint8_t addr, uint16_t vel, uint8_t acc, uint8_t raF, bool snF);
void Emm_V5_QPos_Control(uint8_t addr, int32_t clk);
void Emm_V5_Stop_Now(uint8_t addr, bool snF);

/* 电机地址 */
#define ADDR    0x02

int main(void)
{
    board_init();                /* USART1 @ 115200 */
    delay_ms(500);               /* 等驱动器启动 */

    /* 使能电机 */
    Emm_V5_En_Control(ADDR, true, 0);
    delay_ms(50);

    /* 快速位置模式: 速度 300rpm, 加速度 10, raF=2 (相对当前位置) */
    Emm_V5_Set_QPos_Params(ADDR, 300, 10, 2, 0);
    delay_ms(10);

    while (1)
    {
        /* 正转 1 圈 (3200 脉冲 = 360° @ 16细分) */
        Emm_V5_QPos_Control(ADDR, 3200);
        delay_ms(2000);

        /* 反转 1 圈 */
        Emm_V5_QPos_Control(ADDR, -3200);
        delay_ms(2000);
    }
}
