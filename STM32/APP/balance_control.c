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
 *   output_px = Kp*e + Kd*vel + Ki*∫e
 *
 *   球偏右 → error>0 → output>0 → CW → 管口升高 → 球向左滚 → 回中点
 *   球偏左 → error<0 → output<0 → CCW → 管口降低 → 球向右滚 → 回中点
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdlib.h>
#include "balance_control.h"

/* ========== 配置 ========== */

/* 运行时可调参数。串口协议以千分之一为传输单位。 */
static int16_t cfg_center_px = 320;
static float cfg_deadzone_px = 10.0f;
static float cfg_kp = 0.20f;
static float cfg_kd = 0.80f;
static float cfg_ki = 0.0f;
static float cfg_integral_limit = 600.0f;
static float cfg_min_pos_pulse = 160.0f;
static float cfg_min_neg_pulse = 120.0f;
static float cfg_output_pos_limit = 160.0f;
static float cfg_output_neg_limit = 120.0f;
static float cfg_level_trim_pulse = 0.0f;

/* PD output unit: motor pulses relative to the level reference. */


#define CONTROL_INTERVAL_MS  20
#define RX_TIMEOUT_MS        300
#define MIN_DRIVE_VEL_PX_S   30.0f

/* ========== 状态 ========== */

static float    integral = 0.0f;
static uint32_t last_control_time = 0;
static uint32_t last_rx_time = 0;
static uint16_t last_sample_period_ms = 0;
static uint8_t  target_valid = 0;
static uint8_t  motors_stopped = 1;
/* 调参固件上电不自动闭环，必须由 PC 明确发送 RUN 1。 */
static uint8_t  control_enabled = 0;
static int16_t  current_ball_pos = 0;
static int16_t  current_ball_vel = 0;
static int16_t  last_error_px = 0;
static float    last_output_px = 0.0f;
static int32_t  last_target_pulse = 0;

extern void motor_set_target_pulse(int32_t target_pulse);
extern void motor_stop(void);
extern void motor_enable(void);

/* ========== 坐标更新 ========== */

void update_target(int16_t pos_px, int16_t vel_px, uint32_t now)
{
    uint32_t sample_period;

    if (last_rx_time != 0U) {
        sample_period = now - last_rx_time;
        if (sample_period > 65535U) sample_period = 65535U;
        last_sample_period_ms = (uint16_t)sample_period;
    }
    current_ball_pos = pos_px;
    current_ball_vel = vel_px;
    target_valid = 1;
    last_rx_time = now;
    motors_stopped = 0;
}

void clear_target(void)
{
    /*
     * Keep the last accepted sample across a single missed/rejected frame.
     * check_rx_timeout() invalidates it after RX_TIMEOUT_MS, so transient YOLO
     * misses do not stop and restart the controller every frame.
     */
}

/* ========== 控制 Tick ========== */

void balance_tick(uint32_t now)
{
    if (!control_enabled) return;
    if (!target_valid) return;
    if ((now - last_rx_time) > RX_TIMEOUT_MS) return;
    if ((now - last_control_time) < CONTROL_INTERVAL_MS) return;

    last_control_time = now;

    /* 误差: 球偏右为正, 偏左为负 */
    float raw_error_px = (float)(current_ball_pos - cfg_center_px);
    float error_px = raw_error_px;

    /* 球速度 像素/秒 (带符号) */
    float vel_px = (float)current_ball_vel;

    /*
     * Within the position dead zone, stop adding integral but retain the
     * accumulated correction.  Velocity damping remains active so the pipe
     * can brake the ball before it crosses centre.
     */
    if (error_px > -cfg_deadzone_px && error_px < cfg_deadzone_px) {
        error_px = 0.0f;
    }

    /* Integrate only when enabled and not winding farther into a limit. */
    float correction_px = cfg_kp * error_px +
                          cfg_kd * vel_px +
                          cfg_ki * integral;
    float output_px = cfg_level_trim_pulse + correction_px;
    if (cfg_ki > 0.0f &&
        !((output_px >= cfg_output_pos_limit && error_px > 0.0f) ||
          (output_px <= -cfg_output_neg_limit && error_px < 0.0f))) {
        integral += error_px * (CONTROL_INTERVAL_MS / 1000.0f);
        if (integral > cfg_integral_limit)  integral = cfg_integral_limit;
        if (integral < -cfg_integral_limit) integral = -cfg_integral_limit;
    } else if (cfg_ki <= 0.0f) {
        integral = 0.0f;
    }

    correction_px = cfg_kp * error_px +
                    cfg_kd * vel_px +
                    cfg_ki * integral;

    /*
     * 实机确认 75 脉冲及以下无法克服机构/钢球静摩擦，80 脉冲才会
     * 稳定起动。位置偏差或明显速度存在时，把非零校正抬升到最小
     * 有效脉冲；速度项改变校正符号时会提前反向制动。
     */
    if (vel_px > -MIN_DRIVE_VEL_PX_S &&
        vel_px < MIN_DRIVE_VEL_PX_S) {
        if (raw_error_px >= cfg_deadzone_px) {
            /*
             * Apply the positive kick only while the requested correction is
             * still positive.  If D has already made it negative, preserve
             * that early reverse-braking command instead of overwriting it.
             */
            if (correction_px > 0.0f &&
                correction_px < cfg_min_pos_pulse) {
                correction_px = cfg_min_pos_pulse;
            }
        } else if (raw_error_px <= -cfg_deadzone_px) {
            if (correction_px < 0.0f &&
                correction_px > -cfg_min_neg_pulse) {
                correction_px = -cfg_min_neg_pulse;
            }
        } else {
            correction_px = 0.0f;
        }
    }

    output_px = cfg_level_trim_pulse + correction_px;

    if (output_px > cfg_output_pos_limit)  output_px = cfg_output_pos_limit;
    if (output_px < -cfg_output_neg_limit) output_px = -cfg_output_neg_limit;

    /* 像素 → 脉冲 */
    int32_t pulse = (int32_t)(output_px + ((output_px >= 0.0f) ? 0.5f : -0.5f));
    if (abs(pulse) < 2) pulse = 0;

    last_error_px = (int16_t)error_px;
    last_output_px = output_px;
    last_target_pulse = pulse;
    motor_set_target_pulse(pulse);
    motors_stopped = 0;
}

/* ========== 超时停车 ========== */

void check_rx_timeout(uint32_t now)
{
    if (!control_enabled) return;
    if ((now - last_rx_time) > RX_TIMEOUT_MS && !motors_stopped) {
        int32_t trim_pulse = (int32_t)(cfg_level_trim_pulse +
                              ((cfg_level_trim_pulse >= 0.0f) ? 0.5f : -0.5f));
        motor_set_target_pulse(trim_pulse);
        motor_enable();
        motors_stopped = 1;
        target_valid = 0;
        integral = 0.0f;
        last_output_px = cfg_level_trim_pulse;
        last_target_pulse = trim_pulse;
    }
}

void balance_get_snapshot(BalanceSnapshot *snapshot)
{
    if (snapshot == 0) return;

    snapshot->center_px = cfg_center_px;
    snapshot->deadzone_milli = (int32_t)(cfg_deadzone_px * 1000.0f);
    snapshot->kp_milli = (int32_t)(cfg_kp * 1000.0f);
    snapshot->kd_milli = (int32_t)(cfg_kd * 1000.0f);
    snapshot->ki_milli = (int32_t)(cfg_ki * 1000.0f);
    snapshot->trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    snapshot->min_pos_milli = (int32_t)(cfg_min_pos_pulse * 1000.0f);
    snapshot->min_neg_milli = (int32_t)(cfg_min_neg_pulse * 1000.0f);
    snapshot->limit_pos_milli = (int32_t)(cfg_output_pos_limit * 1000.0f);
    snapshot->limit_neg_milli = (int32_t)(cfg_output_neg_limit * 1000.0f);
    snapshot->ball_pos = current_ball_pos;
    snapshot->ball_vel = current_ball_vel;
    snapshot->raw_error_px = current_ball_pos - cfg_center_px;
    snapshot->error_px = last_error_px;
    snapshot->integral_milli = (int32_t)(integral * 1000.0f);
    snapshot->output_milli = (int32_t)(last_output_px * 1000.0f);
    snapshot->target_pulse = last_target_pulse;
    snapshot->last_rx_ms = last_rx_time;
    snapshot->sample_period_ms = last_sample_period_ms;
    snapshot->target_valid = target_valid;
    snapshot->enabled = control_enabled;
}

int balance_set_center(int32_t value)
{
    if (value < 0 || value > 1023) return 0;
    cfg_center_px = (int16_t)value;
    integral = 0.0f;
    return 1;
}

int balance_set_deadzone_milli(int32_t value)
{
    if (value < 0 || value > 30000) return 0;
    cfg_deadzone_px = value / 1000.0f;
    return 1;
}

int balance_set_kp_milli(int32_t value)
{
    if (value < 0 || value > 2000) return 0;
    cfg_kp = value / 1000.0f;
    return 1;
}

int balance_set_kd_milli(int32_t value)
{
    if (value < 0 || value > 2000) return 0;
    cfg_kd = value / 1000.0f;
    return 1;
}

int balance_set_ki_milli(int32_t value)
{
    if (value < 0 || value > 200) return 0;
    cfg_ki = value / 1000.0f;
    integral = 0.0f;
    return 1;
}

int balance_set_trim_milli(int32_t value)
{
    int32_t pos_limit_milli = (int32_t)(cfg_output_pos_limit * 1000.0f);
    int32_t neg_limit_milli = (int32_t)(cfg_output_neg_limit * 1000.0f);
    int32_t min_pos_milli = (int32_t)(cfg_min_pos_pulse * 1000.0f);
    int32_t min_neg_milli = (int32_t)(cfg_min_neg_pulse * 1000.0f);
    if (value < -neg_limit_milli || value > pos_limit_milli) return 0;
    if (value + min_pos_milli > pos_limit_milli) return 0;
    if (min_neg_milli - value > neg_limit_milli) return 0;
    cfg_level_trim_pulse = value / 1000.0f;
    return 1;
}

int balance_set_min_drive_milli(int32_t value)
{
    int32_t trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    int32_t pos_limit_milli = (int32_t)(cfg_output_pos_limit * 1000.0f);
    int32_t neg_limit_milli = (int32_t)(cfg_output_neg_limit * 1000.0f);
    if (value < 0 || value > 200000) return 0;
    if (trim_milli + value > pos_limit_milli) return 0;
    if (value - trim_milli > neg_limit_milli) return 0;
    cfg_min_pos_pulse = value / 1000.0f;
    cfg_min_neg_pulse = value / 1000.0f;
    return 1;
}

int balance_set_min_pos_milli(int32_t value)
{
    int32_t limit_milli = (int32_t)(cfg_output_pos_limit * 1000.0f);
    int32_t trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    if (value < 0 || value > 200000) return 0;
    if (trim_milli + value > limit_milli) return 0;
    cfg_min_pos_pulse = value / 1000.0f;
    return 1;
}

int balance_set_min_neg_milli(int32_t value)
{
    int32_t limit_milli = (int32_t)(cfg_output_neg_limit * 1000.0f);
    int32_t trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    if (value < 0 || value > 200000) return 0;
    if (value - trim_milli > limit_milli) return 0;
    cfg_min_neg_pulse = value / 1000.0f;
    return 1;
}

int balance_set_limit_milli(int32_t value)
{
    if (!balance_set_limit_pos_milli(value)) return 0;
    if (!balance_set_limit_neg_milli(value)) return 0;
    return 1;
}

int balance_set_limit_pos_milli(int32_t value)
{
    int32_t trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    int32_t min_pos_milli = (int32_t)(cfg_min_pos_pulse * 1000.0f);
    if (value < 2000 || value > 200000) return 0;
    if (trim_milli > value) return 0;
    if (trim_milli + min_pos_milli > value) return 0;
    cfg_output_pos_limit = value / 1000.0f;
    return 1;
}

int balance_set_limit_neg_milli(int32_t value)
{
    int32_t trim_milli = (int32_t)(cfg_level_trim_pulse * 1000.0f);
    int32_t min_neg_milli = (int32_t)(cfg_min_neg_pulse * 1000.0f);
    if (value < 2000 || value > 200000) return 0;
    if (trim_milli < -value) return 0;
    if (min_neg_milli - trim_milli > value) return 0;
    cfg_output_neg_limit = value / 1000.0f;
    return 1;
}

void balance_reset_integral(void)
{
    integral = 0.0f;
}

void balance_set_enabled(uint8_t enabled)
{
    control_enabled = enabled ? 1 : 0;
    target_valid = 0;
    integral = 0.0f;

    if (control_enabled) {
        motor_enable();
        motors_stopped = 1;
    } else {
        motor_stop();
        motors_stopped = 1;
        last_output_px = 0.0f;
        last_target_pulse = 0;
    }
}
