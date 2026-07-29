/**
 * 电机位置模式测试 — 上电自动来回转
 *
 * 纯电机测试, 不依赖 MaixCam / 视觉
 *
 * 逻辑:
 *   编码器校准 → 使能
 *   → 正转 1 圈 (3200 脉冲 @ 16细分)
 *   → 等 2 秒
 *   → 反转 1 圈 (3200 脉冲)
 *   → 等 2 秒
 *   → 循环
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdbool.h>

void board_init(void);
void delay_ms(int32_t ms);

void Emm_V5_Trig_Encoder_Cal(uint8_t addr);
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF);
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc,
                        uint32_t clk, uint8_t raF, bool snF);

#define ADDR    0x01

int main(void)
{
    board_init();
    delay_ms(500);

    /* 编码器校准 */
    Emm_V5_Trig_Encoder_Cal(ADDR);
    delay_ms(100);

    /* 使能 */
    Emm_V5_En_Control(ADDR, true, 0);
    delay_ms(100);

    while (1)
    {
        /* Pos_Control(addr, dir, vel, acc, pulse, raF, snF)
         * dir: 0=CW, 非0=CCW
         * raF: 1=增量模式
         */
        Emm_V5_Pos_Control(ADDR, 0, 300, 10, 3200, 1, 0);
        delay_ms(2000);

        Emm_V5_Pos_Control(ADDR, 1, 300, 10, 3200, 1, 0);
        delay_ms(2000);
    }
}
