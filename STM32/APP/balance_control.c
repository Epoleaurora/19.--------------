/**
 * 水管单轴平衡 — PD 控制
 *
 * 从 MaixCam 收到 X 坐标 → PD → ZDT 电机速度
 * 只控制 X 轴 (水管长度方向), Y 轴忽略
 *
 * 控制逻辑:
 *   error = ball_x - CENTER_X
 *   output = error * KP + derror * KD
 *   output > 0 → 电机正转, < 0 → 反转
 *   |output| 限制在 MAX_RPM 以内
 *
 * 死区: |error| <= DEADZONE 不响应 (防微抖)
 * 超时: 收不到坐标超过 TIMEOUT_MS → 停车保持
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdlib.h>

/* ========== 配置 (根据实际调整) ========== */

/* 图像中心: 相机分辨率一半.
 *   YOLO26 @ 1024x768 → 512
 *   如果换低分辨率模型, 改这里 */
#define CENTER_X      512

/* 死区: 球在中心 ± 像素内不动作 (防微抖) */
#define DEADZONE        5

/* PD 参数 (先只调 P, D 抑制超调) */
#define KP              0.8f
#define KD              2.0f

/* 电机限制 */
#define MAX_RPM        200      /* 最高转速 */
#define MIN_RPM         10      /* 最低有效转速 (低于此直接停) */
#define ACCEL           15      /* 加速度 */

/* 时间参数 */
#define CONTROL_INTERVAL_MS  10   /* 控制周期 (10ms = 100Hz) */
#define RX_TIMEOUT_MS        300  /* 收不到坐标 300ms → 停车 */

/* ========== 状态 ========== */

static int16_t  prev_error = 0;
static uint32_t last_control_time = 0;
static uint32_t last_rx_time = 0;
static uint8_t  motors_stopped = 1;
static uint8_t  target_valid = 0;
static uint16_t target_x = 0;

/* 外部依赖 */
extern uint32_t tick;
extern void motor_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc);
extern void motor_stop(uint8_t addr);
extern void motor_enable(uint8_t addr);

/* ========== 坐标更新 (串口解析后调用) ========== */

void update_target_x(uint16_t x, uint32_t now)
{
    target_x = x;
    target_valid = 1;
    last_rx_time = now;
    motors_stopped = 0;
}

/* ========== 丢失信号 ========== */

void clear_target(void)
{
    target_valid = 0;
}

/* ========== PD 控制 Tick ========== */

void balance_tick(uint32_t now)
{
    if (!target_valid)
        return;
    if ((now - last_control_time) < CONTROL_INTERVAL_MS)
        return;

    last_control_time = now;
    target_valid = 0;   /* 每帧只控制一次, 等新坐标 */

    int16_t error = (int16_t)(target_x - CENTER_X);
    int16_t derror = error - prev_error;
    prev_error = error;

    /* 死区判断 */
    if (abs(error) <= DEADZONE) {
        prev_error = 0;
        if (!motors_stopped) {
            motor_speed(0x01, 0, 0, ACCEL);
            motors_stopped = 1;
        }
        return;
    }

    /* PD 计算 */
    float out = error * KP + derror * KD;
    uint16_t rpm = (uint16_t)((out > 0 ? out : -out) + 0.5f);
    uint8_t dir = (out > 0) ? 1 : 0;   /* 方向根据实际接线调整 */

    if (rpm > MAX_RPM) rpm = MAX_RPM;
    if (rpm < MIN_RPM) rpm = MIN_RPM;

    motor_speed(0x01, dir, rpm, ACCEL);
    motors_stopped = 0;
}

/* ========== 超时停车 ========== */

void check_rx_timeout(uint32_t now)
{
    if ((now - last_rx_time) > RX_TIMEOUT_MS && !motors_stopped) {
        motor_speed(0x01, 0, 0, ACCEL);
        motor_enable(0x01);    /* 使能保持, 不让管子自由落体 */
        motors_stopped = 1;
        target_valid = 0;
        prev_error = 0;
    }
}
