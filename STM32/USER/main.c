/**
 * 水管单轴平衡控制 — 主函数 (达尔闻方案)
 *
 * 功能:
 *   1. 从 MaixCam (USART3) 接收 P{xxx}V{xxx}C{x}\n
 *   2. PD + 速度前馈 → ZDT 闭环步进 (USART1) 位置模式
 *   3. 定期读取编码器反馈
 *
 * 接线:
 *   USART1 (PA9 TX, PA10 RX) → ZDT 驱动器 (115200, 由 board.c 初始化)
 *   USART2 (PA2 TX, PA3 RX)  ↔ PC USB-TTL (115200, 在线调参)
 *   USART3 (PB11 RX) ← MaixCam UART4 TX (115200)
 *
 * 电机: 快速位置模式, raF=2 (相对当前位置)
 *   16 细分下 3200 脉冲 = 360°
 *
 * Keil 项目需要添加的源文件:
 *   USER\main.c
 *   APP\balance_control.c
 *   APP\maixcam_uart_receive.c
 *   APP\zdt_motor_cmd.c
 *   APP\systick_timer.c
 * 并添加 include path: ..\..\APP; ..\..\USER
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "balance_control.h"
#include "debug_uart.h"

/* ========== 引入模块 ========== */

/* --- SysTick 1ms (systick_timer.c) --- */
extern volatile uint32_t tick;
void timer_init(void);
void delay_ms(uint32_t ms);
uint32_t get_tick(void);

/* --- MaixCam UART 接收 (maixcam_uart_receive.c) --- */
extern volatile uint8_t  rx_complete_flag;
extern volatile char     rx_parsed_buffer[32];
extern volatile int16_t  ball_pos;
extern volatile int16_t  ball_vel;
extern volatile uint8_t  ball_conf;
volatile uint32_t vision_reject_count = 0;

void maixcam_uart_init(uint32_t baud);
int  parse_pvc(const char *buf, int16_t *pos, int16_t *vel, uint8_t *conf);

/* --- ZDT 电机 位置模式 (zdt_motor_cmd.c) --- */
void motor_pos_init(void);
void motor_set_zero_here(void);
void motor_set_target_pulse(int32_t target_pulse);
void motor_stop(void);
void motor_enable(void);
void motor_disable(void);
void motor_set_speed_accel(uint16_t rpm, uint8_t acc);

/* --- BSP (board.c, 初始化 USART1) --- */
void board_init(void);

/* ========== 视觉输入防跳变 ========== */

#define VISION_MIN_CONF          4
#define VISION_MAX_STEP_PX      30
#define VISION_PENDING_MATCH_PX 10
#define VISION_CONFIRM_FRAMES    3
#define VISION_MAX_ABS_VEL     600

static uint8_t vision_filter_valid = 0;
static int16_t vision_last_pos = 0;
static int16_t vision_pending_pos = 0;
static uint8_t vision_pending_count = 0;

static int vision_accept_sample(int16_t pos, int16_t vel, uint8_t conf,
                                int16_t *accepted_pos, int16_t *accepted_vel)
{
    int32_t step;
    int32_t pending_delta;

    if (conf < VISION_MIN_CONF) {
        vision_reject_count++;
        return 0;
    }

    if (vel > VISION_MAX_ABS_VEL) vel = VISION_MAX_ABS_VEL;
    if (vel < -VISION_MAX_ABS_VEL) vel = -VISION_MAX_ABS_VEL;

    if (!vision_filter_valid) {
        vision_filter_valid = 1;
        vision_last_pos = pos;
        vision_pending_count = 0;
        *accepted_pos = pos;
        *accepted_vel = vel;
        return 1;
    }

    step = (int32_t)pos - vision_last_pos;
    if (step < 0) step = -step;

    if (step <= VISION_MAX_STEP_PX) {
        vision_last_pos = pos;
        vision_pending_count = 0;
        *accepted_pos = pos;
        *accepted_vel = vel;
        return 1;
    }

    pending_delta = (int32_t)pos - vision_pending_pos;
    if (pending_delta < 0) pending_delta = -pending_delta;
    if (vision_pending_count > 0 &&
        pending_delta <= VISION_PENDING_MATCH_PX) {
        vision_pending_count++;
    } else {
        vision_pending_pos = pos;
        vision_pending_count = 1;
    }

    if (vision_pending_count >= VISION_CONFIRM_FRAMES) {
        vision_last_pos = pos;
        vision_pending_count = 0;
        *accepted_pos = pos;
        *accepted_vel = vel;
        return 1;
    }

    vision_reject_count++;
    return 0;
}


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

        static volatile uint8_t rx_idx = 0;
        static volatile uint8_t rx_buffer[32];

        if (c == '\n') {
            rx_buffer[rx_idx] = '\0';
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


/* ========== 主函数 ========== */

int main(void)
{
    /*
     * 初始化顺序:
     *   1. BSP board_init → USART1 (电机) @ 115200, 中断+FIFO
     *   2. timer_init    → SysTick 1ms
     *   3. maixcam_uart_init → USART3 (MaixCam) @ 115200
     *   4. debug_uart_init → USART2 (PC 调参) @ 115200
     */
    board_init();            /* USART1 + NVIC + 时钟 */
    timer_init();            /* SysTick 1ms */
    maixcam_uart_init(115200); /* USART3 ← MaixCam */
    debug_uart_init(115200); /* USART2 ↔ PC USB-TTL */

    delay_ms(200);

    /* 使能电机 + 设快速位置参数 */
    motor_pos_init();
    uint32_t now;

    while (1) {
        now = get_tick();

        /* --- 解析 MaixCam 新坐标 --- */
        if (rx_complete_flag) {
            rx_complete_flag = 0;

            int16_t p, v;
            int16_t filtered_p, filtered_v;
            uint8_t c;
            if (parse_pvc((const char *)rx_parsed_buffer, &p, &v, &c)) {
                if (vision_accept_sample(p, v, c,
                                         &filtered_p, &filtered_v)) {
                    ball_pos  = filtered_p;
                    ball_vel  = filtered_v;
                    ball_conf = c;
                    update_target(filtered_p, filtered_v, now);
                } else {
                    clear_target();
                }
            } else {
                clear_target();
            }
        }

        /* --- 处理在线调参命令并非阻塞发送遥测 --- */
        debug_uart_task(now);

        /* --- 平衡控制 --- */
        balance_tick(now);

        /* --- 超时停车 --- */
        check_rx_timeout(now);
    }
}
