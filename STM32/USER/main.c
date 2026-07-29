/**
 * 水管单轴平衡控制 — 主函数
 *
 * 功能:
 *   1. 从 MaixCam (USART3) 接收 X{xxx}Y{xxx}\n 坐标
 *   2. 解析 X 坐标, 忽略 Y
 *   3. PD 控制 → ZDT 步进电机 (USART1) 调水管倾斜
 *
 * 接线:
 *   USART1 (PA9 TX) → ZDT_MCE 驱动器 (115200)
 *   USART3 (PB11 RX) ← MaixCam UART4 TX (115200)
 *
 * 电机地址: 0x01
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

/* ========== 引入模块 ========== */

/* --- SysTick 1ms (systick_timer.c) --- */
extern volatile uint32_t tick;
void timer_init(void);
void delay_ms(uint32_t ms);
uint32_t get_tick(void);

/* --- MaixCam UART 接收 (maixcam_uart_receive.c) --- */
extern volatile uint8_t  rx_complete_flag;
extern volatile char     rx_parsed_buffer[32];

void maixcam_uart_init(uint32_t baud);
int  parse_coord(const char *buf, uint16_t *x, uint16_t *y);

/* --- ZDT 电机 (zdt_motor_cmd.c) --- */
void motor_uart_init(uint32_t baud);
void motor_enable(uint8_t addr);
void motor_disable(uint8_t addr);
void motor_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc);
void motor_stop(uint8_t addr);

/* --- 平衡控制 (balance_control.c) --- */
void update_target_x(uint16_t x, uint32_t now);
void clear_target(void);
void balance_tick(uint32_t now);
void check_rx_timeout(uint32_t now);


/* ========== 中断服务 ========== */

void SysTick_Handler(void)
{
    tick++;
}

void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        uint8_t c = (uint8_t)(USART3->DR & 0xFF);
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);

        /* 换行结束一帧 */
        static volatile uint8_t rx_idx = 0;
        static volatile uint8_t rx_buffer[32];

        if (c == '\n') {
            rx_buffer[rx_idx] = '\0';
            /* 复制到解析缓冲区 */
            for (uint8_t i = 0; i < 32; i++) {
                rx_parsed_buffer[i] = (char)rx_buffer[i];
                if (rx_parsed_buffer[i] == '\0') break;
            }
            rx_complete_flag = 1;
            rx_idx = 0;
        } else if (c != '\r' && rx_idx < 31) {
            rx_buffer[rx_idx++] = c;
        }
    }
}


/* ========== GPIO 初始化 (仅用到的引脚) ========== */

static void gpio_init(void)
{
    /* 使能 AFIO 时钟 (如需重映射) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
}


/* ========== 主函数 ========== */

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    timer_init();              /* SysTick 1ms */
    gpio_init();
    maixcam_uart_init(115200); /* USART3 ← MaixCam */
    motor_uart_init(115200);   /* USART1 → ZDT 电机 */
    delay_ms(200);

    motor_enable(0x01);
    delay_ms(50);
    motor_speed(0x01, 0, 0, 15);  /* 初始停在 0 速 */
    delay_ms(20);

    /* 等待 MaixCam 启动, 暂时停车 */
    motor_stop(0x01);

    uint32_t now;

    while (1) {
        now = get_tick();

        /* 有新坐标? */
        if (rx_complete_flag) {
            rx_complete_flag = 0;

            uint16_t tx, ty;
            if (parse_coord(rx_parsed_buffer, &tx, &ty)) {
                /* 只取 X (水管长度方向) */
                update_target_x(tx, now);
            } else {
                /* X---Y--- 丢失信号 */
                clear_target();
            }
        }

        /* PD 控制 (按 CONTROL_INTERVAL_MS 周期执行) */
        balance_tick(now);

        /* 超时停车保护 */
        check_rx_timeout(now);
    }
}
