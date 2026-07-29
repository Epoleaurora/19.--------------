/**
 * SysTick 1ms 软件定时器
 *
 * 提供全局 tick 计数和 delay_ms 阻塞延时。
 */

#include "stm32f10x.h"
#include <stdint.h>

volatile uint32_t tick = 0;

void timer_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000)) {
        while (1);
    }
}

void delay_ms(uint32_t ms)
{
    uint32_t start = tick;
    while ((tick - start) < ms);
}

uint32_t get_tick(void)
{
    return tick;
}
