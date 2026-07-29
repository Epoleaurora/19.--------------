/**
 * 水管单轴平衡控制 — STM32F103C8T6
 *
 * 功能:
 *   从 MaixCam (USART3) 接收 X{xxx}Y{xxx}\n
 *   只取 X 坐标, PD 控制 → ZDT 步进电机 (USART1) 调水管倾斜
 *
 * 硬件:
 *   MaixCam UART4 (A21/A22) → STM32 USART3 (PB10/PB11)
 *   STM32   USART1 (PA9/PA10) → ZDT_MCE 电机 (地址 0x02)
 *
 * 机械:
 *   水管中间支撑, 一端步进电机控制支架高度 → 控制水管倾斜角度
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>


/* ==================================================================
 *  配置 (根据实际调整)
 * ================================================================ */

/* 图像中心 X: 相机分辨率一半
 *   YOLO26 @ 1024x768 → 512
 *   如果用 320x240 颜色追踪 → 160   */
#define CENTER_X       512

/* 死区: 球在中心 ± 像素内不动作 (防微抖) */
#define DEADZONE         5

/* PD 参数 */
#define KP               0.3f    /* 比例: 偏差 → 转速 */
#define KD               1.0f    /* 微分: 抑制超调 */

/* 电机限制 */
#define MAX_RPM         100      /* 最高转速 */
#define MIN_RPM          10      /* 低于此直接停 (电机可能不转) */
#define ACCEL             0      /* 加速度 (0=立即响应, 正反切换更快) */

/* 时间参数 */
#define CONTROL_INTERVAL_MS  10  /* 控制周期 10ms (100Hz) */
#define RX_TIMEOUT_MS       300 /* 收不到坐标 300ms → 停车 */


/* ==================================================================
 *  1. SysTick — 1ms 定时基准
 * ================================================================ */

static volatile uint32_t tick = 0;

void SysTick_Handler(void) {
    tick++;
}

static void delay_init(void) {
    if (SysTick_Config(SystemCoreClock / 1000)) {
        while (1);
    }
}

static void delay_ms(uint32_t ms) {
    uint32_t start = tick;
    while ((tick - start) < ms);
}

static uint32_t get_tick(void) {
    return tick;
}


/* ==================================================================
 *  2. USART1 — 向 ZDT 步进电机发指令 (PA9 TX, PA10 RX)
 * ================================================================ */

static void usart1_init(uint32_t baud) {
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

static void usart1_send_byte(uint8_t data) {
    USART1->DR = data;
    while (!(USART1->SR & USART_FLAG_TXE));
}

static void usart1_send_cmd(uint8_t *cmd, uint8_t len) {
    for (uint8_t i = 0; i < len; i++) usart1_send_byte(cmd[i]);
}

static void motor_enable(uint8_t addr) {
    uint8_t cmd[6] = { addr, 0xF3, 0xAB, 0x01, 0x00, 0x6B };
    usart1_send_cmd(cmd, 6);
}

static void motor_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc) {
    uint8_t cmd[8] = { addr, 0xF6, dir,
                       (uint8_t)(rpm >> 8), (uint8_t)(rpm),
                       acc, 0x00, 0x6B };
    usart1_send_cmd(cmd, 8);
}

static void motor_stop(uint8_t addr) {
    uint8_t cmd[5] = { addr, 0xFE, 0x98, 0x00, 0x6B };
    usart1_send_cmd(cmd, 5);
}


/* ==================================================================
 *  3. USART3 — 接收 MaixCam 坐标 (PB10 TX, PB11 RX)
 *     格式: X{xxx}Y{xxx}\n
 * ================================================================ */

#define RX_BUF_SIZE  32

static volatile uint8_t rx_buffer[RX_BUF_SIZE];
static volatile uint8_t rx_idx = 0;
static volatile uint8_t rx_complete = 0;
static char process_buffer[RX_BUF_SIZE];

static void usart3_init(uint32_t baud) {
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_11;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &usart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel                   = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART3, ENABLE);
}

void USART3_IRQHandler(void) {
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        uint8_t c = (uint8_t)(USART3->DR & 0xFF);
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);

        if (c == '\n') {
            rx_buffer[rx_idx] = '\0';
            rx_complete = 1;
            rx_idx = 0;
        } else if (c != '\r' && rx_idx < RX_BUF_SIZE - 1) {
            rx_buffer[rx_idx++] = c;
        }
    }
}

static int parse_coord(const char *buf, uint16_t *x, uint16_t *y) {
    const char *xp = strstr(buf, "X");
    const char *yp = strstr(buf, "Y");
    if (!xp || !yp) return 0;
    if (xp[1] == '-') return 0;       /* X---Y--- 丢失信号 */
    *x = (uint16_t)atoi(xp + 1);
    *y = (uint16_t)atoi(yp + 1);
    return 1;
}


/* ==================================================================
 *  4. PD 平衡控制 (单轴: 只控制水管倾斜)
 *
 *     error = ball_x - CENTER_X
 *     output = error * KP + derror * KD
 *     output > 0 → 电机正转 (一个方向)
 *     output < 0 → 反转 (另一个方向)
 * ================================================================ */

static int16_t prev_error = 0;
static uint32_t last_control_time = 0;
static uint32_t last_rx_time = 0;
static uint8_t  target_valid = 0;
static uint8_t  motors_stopped = 1;
static uint16_t target_x = 0;

static void update_coord(uint16_t x, uint32_t now) {
    target_x = x;
    target_valid = 1;
    last_rx_time = now;
    motors_stopped = 0;
}

static void clear_target(void) {
    target_valid = 0;
}

static void balance_tick(uint32_t now) {
    if (!target_valid) return;
    if ((now - last_control_time) < CONTROL_INTERVAL_MS) return;

    last_control_time = now;
    target_valid = 0;   /* 等下一帧新坐标 */

    int16_t error = (int16_t)(target_x - CENTER_X);
    int16_t derror = error - prev_error;
    prev_error = error;

    /* 死区 */
    if (abs(error) <= DEADZONE) {
        prev_error = 0;
        if (!motors_stopped) {
            motor_speed(0x02, 0, 0, ACCEL);
            motors_stopped = 1;
        }
        return;
    }

    /* PD */
    float out = error * KP + derror * KD;
    uint16_t rpm = (uint16_t)((out > 0 ? out : -out) + 0.5f);
    uint8_t dir = (out > 0) ? 1 : 0;   /* 方向不对就交换 0/1 */

    if (rpm > MAX_RPM) rpm = MAX_RPM;
    if (rpm < MIN_RPM) rpm = MIN_RPM;

    motor_speed(0x02, dir, rpm, ACCEL);
    motors_stopped = 0;
}

static void check_timeout(uint32_t now) {
    if ((now - last_rx_time > RX_TIMEOUT_MS) && !motors_stopped) {
        motor_speed(0x02, 0, 0, ACCEL);
        motor_enable(0x02);   /* 使能保持, 防止自由落体 */
        motors_stopped = 1;
        target_valid = 0;
        prev_error = 0;
    }
}


/* ==================================================================
 *  5. 主函数
 * ================================================================ */

int main(void) {
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    delay_init();            /* SysTick 1ms */
    usart1_init(115200);     /* → ZDT 电机 */
    usart3_init(115200);     /* ← MaixCam */

    delay_ms(500);
    motor_enable(0x02);      /* 使能电机 */
    delay_ms(50);
    motor_speed(0x02, 0, 0, ACCEL);  /* 初始停止 */

    uint32_t now;

    while (1) {
        now = get_tick();

        /* 有新坐标? */
        if (rx_complete) {
            rx_complete = 0;
            /* 复制到处理缓冲区 (双缓冲安全) */
            for (uint8_t i = 0; i < RX_BUF_SIZE; i++) {
                process_buffer[i] = (char)rx_buffer[i];
                if (process_buffer[i] == '\0') break;
            }

            uint16_t tx, ty;
            if (parse_coord(process_buffer, &tx, &ty)) {
                update_coord(tx, now);   /* 只取 X */
            } else {
                clear_target();          /* X---Y--- */
            }
        }

        /* PD 控制 */
        balance_tick(now);

        /* 超时停车 */
        check_timeout(now);
    }
}
