/**
 * 水管单轴平衡 — 位置模式 PD + 速度前馈
 *
 * 输入 (从 MaixCam):
 *   ball_pos:  球位置, 0.1mm
 *   ball_vel:  球速度, 0.1mm/s  (α-β 滤波后)
 *   ball_conf: 置信度 0~9
 *
 * 控制律 (达尔闻):
 *   error_mm = (center - ball_pos) / 10
 *   output_mm = Kp * error_mm - Kd * ball_vel_mms + Ki * integral
 *   motor_pulse = output_mm * PULSE_PER_MM
 *
 * 死区: |error_mm| < DEADZONE_MM → 不动作
 * 超时: 收不到坐标超过 TIMEOUT_MS → 停车保持
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdlib.h>

/* ========== 配置 (根据实际调整) ========== */

/* 水管中心位置 (球的目标位置), 单位 0.1mm
 * 水管 ~250mm → 中心约 1250 (125.0mm)
 * 跑起来后实测球平衡位置再修改 */
#define CENTER_01MM     1250

/* 死区, 单位 mm */
#define DEADZONE_MM      2.0f

/* PD + I 参数 */
#define KP              0.3f    /* 比例增益 (输出 mm / 误差 mm) */
#define KD              0.5f    /* 微分增益 (用球速度, 非误差微分) */
#define KI              0.02f   /* 积分增益 */

/* 积分限幅, 单位 mm */
#define INTEGRAL_LIMIT  50.0f

/* 输出限幅, 单位 mm (防止一步指令过大) */
#define OUTPUT_LIMIT    20.0f

/* 脉冲/毫米 标定
 * 水管倾斜角度 → 球滚动距离的转换
 * 装好机构后实测: 发 N 脉冲 → 球移动 M mm
 * PULSE_PER_MM = N / M */
#define PULSE_PER_MM    100     /* 先设一个值, 实测修正 */

/* 控制周期 & 超时 */
#define CONTROL_INTERVAL_MS  20   /* 20ms = 50Hz (匹配 MaixCam 发送) */
#define RX_TIMEOUT_MS        300

/* ========== 状态 ========== */

static float    integral = 0.0f;
static float    prev_error_mm = 0.0f;
static uint32_t last_control_time = 0;
static uint32_t last_rx_time = 0;
static uint8_t  target_valid = 0;
static uint8_t  motors_stopped = 1;
static int16_t  current_ball_pos = 0;
static int16_t  current_ball_vel = 0;

/* 外部依赖 */
extern void motor_move_to(int32_t delta_pulse);
extern void motor_stop(void);
extern void motor_enable(void);

/* ========== 坐标更新 (串口解析后调用) ========== */

void update_target(int16_t pos_01mm, int16_t vel_01mm, uint32_t now)
{
    current_ball_pos = pos_01mm;
    current_ball_vel = vel_01mm;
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
    if (!target_valid)
        return;
    if ((now - last_control_time) < CONTROL_INTERVAL_MS)
        return;

    last_control_time = now;
    target_valid = 0;

    /* 误差 (mm) */
    float error_mm = (float)(CENTER_01MM - current_ball_pos) / 10.0f;

    /* 球速度 (mm/s), 带符号 */
    float vel_mms = (float)current_ball_vel / 10.0f;

    /* 死区 */
    if (error_mm > -DEADZONE_MM && error_mm < DEADZONE_MM) {
        integral = 0.0f;
        prev_error_mm = error_mm;
        if (!motors_stopped) {
            motor_move_to(0);
            motors_stopped = 1;
        }
        return;
    }

    /* 积分 (带限幅) */
    integral += error_mm * (CONTROL_INTERVAL_MS / 1000.0f);
    if (integral > INTEGRAL_LIMIT)  integral = INTEGRAL_LIMIT;
    if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

    /* 达尔闻控制律: Kp*e - Kd*v + Ki*∫e (用球速度, 非误差微分) */
    float output_mm = KP * error_mm - KD * vel_mms + KI * integral;

    /* 输出限幅 (防止突变) */
    if (output_mm > OUTPUT_LIMIT)  output_mm = OUTPUT_LIMIT;
    if (output_mm < -OUTPUT_LIMIT) output_mm = -OUTPUT_LIMIT;

    prev_error_mm = error_mm;

    /* 转换到脉冲 (输出 mm * 脉冲/mm) */
    int32_t pulse = (int32_t)(output_mm * PULSE_PER_MM);

    /* 最小脉冲过滤 (防微振) */
    if (abs(pulse) < 5) pulse = 0;

    motor_move_to(pulse);
    motors_stopped = 0;
}

/* ========== 超时停车 ========== */

void check_rx_timeout(uint32_t now)
{
    if ((now - last_rx_time) > RX_TIMEOUT_MS && !motors_stopped) {
        motor_move_to(0);
        motor_enable();   /* 保持使能, 不让管子自由落体 */
        motors_stopped = 1;
        target_valid = 0;
        integral = 0.0f;
    }
}

/* ========== 运行中更新参数 (调试用) ========== */

void balance_set_kp(float kp) { /* 外部运行时修改 KP */ (void)kp; }
void balance_set_kd(float kd) { /* 外部运行时修改 KD */ (void)kd; }
