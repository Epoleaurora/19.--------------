/**
 * 水管单轴平衡 — 位置模式 PD + 速度前馈
 *
 * 输入 (从 MaixCam):
 *   ball_pos:  球位置, 像素坐标 X (0~639)
 *   ball_vel:  球速度, 像素/秒  (α-β 滤波后)
 *   ball_conf: 置信度 0~9
 *
 * 机械关系:
 *   电机 CW  (dir=0) → 管口升高 → 球 X 减小 (向左滚)
 *   电机 CCW (dir=1) → 管口降低 → 球 X 增大 (向右滚)
 *
 * 控制律:
 *   error_px = ball_pos - CENTER          (球偏右为正)
 *   output_px = Kp*e - Kd*vel + Ki*∫e
 *
 *   球偏右 → error>0 → output>0 → CW → 管口升高 → 球向左滚 → 回中点
 *   球偏左 → error<0 → output<0 → CCW → 管口降低 → 球向右滚 → 回中点
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdlib.h>

/* ========== 配置 ========== */

/* 画面中心 (640/2 = 320) */
#define CENTER_PX       320

/* 死区, 单位 像素 */
#define DEADZONE_PX      5.0f

/* PD + I 参数 */
#define KP              0.15f
#define KD              0.08f
#define KI              0.01f

#define INTEGRAL_LIMIT  600.0f
#define OUTPUT_LIMIT    35.0f

/* Measured level offset. Positive values command CW at visual centre. */
#define LEVEL_TRIM_PULSE 0.0f

/* PD output unit: motor pulses relative to the level reference. */


#define CONTROL_INTERVAL_MS  20
#define RX_TIMEOUT_MS        300

/* ========== 状态 ========== */

static float    integral = 0.0f;
static uint32_t last_control_time = 0;
static uint32_t last_rx_time = 0;
static uint8_t  target_valid = 0;
static uint8_t  motors_stopped = 1;
static int16_t  current_ball_pos = 0;
static int16_t  current_ball_vel = 0;

extern void motor_set_target_pulse(int32_t target_pulse);
extern void motor_stop(void);
extern void motor_enable(void);

/* ========== 坐标更新 ========== */

void update_target(int16_t pos_px, int16_t vel_px, uint32_t now)
{
    current_ball_pos = pos_px;
    current_ball_vel = vel_px;
    target_valid = 1;
    last_rx_time = now;
    motors_stopped = 0;
}

void clear_target(void)
{
    target_valid = 0;
}

/* ========== 控制 Tick ========== */

void balance_tick(uint32_t now)
{
    if (!target_valid) return;
    if ((now - last_control_time) < CONTROL_INTERVAL_MS) return;

    last_control_time = now;
    target_valid = 0;

    /* 误差: 球偏右为正, 偏左为负 */
    float error_px = (float)(current_ball_pos - CENTER_PX);

    /* 球速度 像素/秒 (带符号) */
    float vel_px = (float)current_ball_vel;

    /*
     * Within the position dead zone, stop adding integral but retain the
     * accumulated correction.  Velocity damping remains active so the pipe
     * can brake the ball before it crosses centre.
     */
    if (error_px > -DEADZONE_PX && error_px < DEADZONE_PX) {
        error_px = 0.0f;
    }

    /* Integrate only when it will not wind farther into the output limit. */
    float output_px = LEVEL_TRIM_PULSE + KP * error_px + KD * vel_px + KI * integral;
    if (!((output_px >= OUTPUT_LIMIT && error_px > 0.0f) ||
          (output_px <= -OUTPUT_LIMIT && error_px < 0.0f))) {
        integral += error_px * (CONTROL_INTERVAL_MS / 1000.0f);
        if (integral > INTEGRAL_LIMIT)  integral = INTEGRAL_LIMIT;
        if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;
    }

    output_px = LEVEL_TRIM_PULSE + KP * error_px + KD * vel_px + KI * integral;

    if (output_px > OUTPUT_LIMIT)  output_px = OUTPUT_LIMIT;
    if (output_px < -OUTPUT_LIMIT) output_px = -OUTPUT_LIMIT;

    /* 像素 → 脉冲 */
    int32_t pulse = (int32_t)output_px;
    if (abs(pulse) < 2) pulse = 0;

    motor_set_target_pulse(pulse);
    motors_stopped = 0;
}

/* ========== 超时停车 ========== */

void check_rx_timeout(uint32_t now)
{
    if ((now - last_rx_time) > RX_TIMEOUT_MS && !motors_stopped) {
        motor_set_target_pulse((int32_t)LEVEL_TRIM_PULSE);
        motor_enable();
        motors_stopped = 1;
        target_valid = 0;
        integral = 0.0f;
    }
}

void balance_set_kp(float kp) { (void)kp; }
void balance_set_kd(float kd) { (void)kd; }
