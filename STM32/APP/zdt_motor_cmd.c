/**
 * ZDT 闭环步进 — 位置模式指令封装
 *
 * 基于张大头 Emm_V5 库，使用快速位置模式:
 *   1. Emm_V5_Set_QPos_Params   — 设一次速度/加速度等参数
 *   2. Emm_V5_QPos_Control      — 每帧发位置指令 (相对当前位置)
 *
 * USART1 由 BSP 的 board_init() 初始化 (中断 + FIFO + IDLE 检测)
 * 电机响应通过 rxFrameFlag 接收
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdbool.h>
#include "Emm_V5.h"

extern uint32_t get_tick(void);

/* 电机地址 */
#define MOTOR_ADDR      0x01
#define TARGET_REFRESH_MS  500

/* 位置模式参数 (运行时可用 motor_set_speed_accel 修改) */
static uint16_t POS_VEL_RPM = 300;   /* 最高转速 */
static uint8_t  POS_ACCEL   = 10;    /* Limit mechanism shock and current surge */
#define POS_SYNC        0       /* snF: 0=立即执行 */
static int32_t  last_target_pulse = 0;
static int32_t  requested_target_pulse = 0;
static uint32_t last_target_time = 0;
static uint32_t target_command_count = 0;
static uint8_t  last_target_valid = 0;
static uint8_t  motor_enabled_state = 0;
static uint16_t target_hold_ms = 100;
static uint16_t target_hysteresis_pulse = 4;

/* ========== 电机初始化 ========== */

void motor_pos_init(void)
{
    /* 使能电机 */
    Emm_V5_En_Control(MOTOR_ADDR, true, 0);
    motor_enabled_state = 1;
}

/* ========== 位置指令 (改用完整位置模式, 和电机测试一致) ========== */

void motor_set_zero_here(void)
{
    Emm_V5_Reset_CurPos_To_Zero(MOTOR_ADDR);
    last_target_valid = 0;
}

static void motor_send_target_pulse(int32_t target_pulse)
{
    uint8_t dir = (target_pulse >= 0) ? 0 : 1;
    uint32_t pulses = (target_pulse >= 0) ? target_pulse : -target_pulse;

    Emm_V5_Pos_Control(MOTOR_ADDR, dir, POS_VEL_RPM, POS_ACCEL,
                       pulses, true, POS_SYNC);
}

void motor_force_target_pulse(int32_t target_pulse)
{
    requested_target_pulse = target_pulse;
    motor_send_target_pulse(target_pulse);
    last_target_pulse = target_pulse;
    last_target_time = get_tick();
    last_target_valid = 1;
    target_command_count++;
}

void motor_set_target_pulse(int32_t target_pulse)
{
    uint32_t now = get_tick();
    uint32_t elapsed;
    int32_t delta = target_pulse - last_target_pulse;
    uint8_t urgent_change;

    requested_target_pulse = target_pulse;
    if (delta < 0) delta = -delta;

    /*
     * X42S receives an absolute-position trajectory.  Reissuing a slightly
     * different target every 20 ms can restart its ACC trajectory before the
     * mechanism moves.  Hold ordinary same-direction updates long enough for
     * the trajectory to progress.  Direction reversal and return-to-level are
     * urgent because they are the braking actions near the setpoint.
     */
    if (!last_target_valid) {
        motor_force_target_pulse(target_pulse);
        return;
    }

    elapsed = now - last_target_time;
    urgent_change =
        ((target_pulse == 0 && last_target_pulse != 0) ||
         (target_pulse > 0 && last_target_pulse < 0) ||
         (target_pulse < 0 && last_target_pulse > 0)) ? 1U : 0U;

    if (!urgent_change && elapsed < target_hold_ms) {
        return;
    }

    if (!urgent_change &&
        delta <= (int32_t)target_hysteresis_pulse &&
        elapsed < TARGET_REFRESH_MS) {
        return;
    }

    motor_force_target_pulse(target_pulse);
}

void motor_move_to(int32_t target_pulse)
{
    motor_force_target_pulse(target_pulse);
}

/* ========== 读取编码器实时位置 ========== */

int motor_read_pos(int32_t *pos_pulse)
{
    /*
     * 发送读取指令 → 等待响应 → 解析
     * 返回: 1=成功, 0=超时/失败
     * pos_pulse: 编码器脉冲数, 正负表示方向
     * 角度 = pos_pulse * 360.0 / 65536.0
    */
    uint32_t start;
    uint8_t matched = 0;

    if (pos_pulse == 0) return 0;

    /* Ignore stale ACKs from the last position command. */
    rxFrameFlag = false;
    Emm_V5_Read_Sys_Params(MOTOR_ADDR, S_CPOS);
    start = get_tick();

    /* Only used while RUN=0. Ignore unrelated ACK frames for up to 100 ms. */
    while ((uint32_t)(get_tick() - start) < 100U) {
        if (rxFrameFlag) {
            rxFrameFlag = false;
            if (rxCount >= 8 && rxCmd[0] == MOTOR_ADDR &&
                rxCmd[1] == 0x36 && rxCmd[7] == 0x6B) {
                matched = 1;
                break;
            }
        }
    }

    /* 解析响应: [addr] [0x36] [sign] [d24] [d16] [d8] [d0] [0x6B] */
    if (!matched || rxCount < 8 || rxCmd[0] != MOTOR_ADDR ||
        rxCmd[1] != 0x36 || rxCmd[7] != 0x6B) return 0;

    uint32_t raw = ((uint32_t)rxCmd[3] << 24) |
                   ((uint32_t)rxCmd[4] << 16) |
                   ((uint32_t)rxCmd[5] << 8)  |
                   ((uint32_t)rxCmd[6] << 0);

    /* sign != 0 表示负角度 */
    if (rxCmd[2]) {
        *pos_pulse = -(int32_t)raw;
    } else {
        *pos_pulse = (int32_t)raw;
    }
    return 1;
}

/* ========== 停止 & 使能 ========== */

void motor_stop(void)
{
    Emm_V5_Stop_Now(MOTOR_ADDR, 0);
    last_target_valid = 0;
}

void motor_enable(void)
{
    Emm_V5_En_Control(MOTOR_ADDR, true, 0);
    motor_enabled_state = 1;
}

void motor_disable(void)
{
    Emm_V5_En_Control(MOTOR_ADDR, false, 0);
    motor_enabled_state = 0;
}

/* ========== 更新快速位置参数 (运行时可调) ========== */

void motor_set_speed_accel(uint16_t rpm, uint8_t acc)
{
    POS_VEL_RPM  = rpm;  /* 更新速度, 下次 motor_move_to 生效 */
    POS_ACCEL    = acc;
}

void motor_get_speed_accel(uint16_t *rpm, uint8_t *acc)
{
    if (rpm != 0) *rpm = POS_VEL_RPM;
    if (acc != 0) *acc = POS_ACCEL;
}

int motor_set_command_hold_ms(uint32_t hold_ms)
{
    if (hold_ms > 500U) return 0;
    target_hold_ms = (uint16_t)hold_ms;
    return 1;
}

int motor_set_command_hysteresis(uint32_t pulse)
{
    if (pulse > 50U) return 0;
    target_hysteresis_pulse = (uint16_t)pulse;
    return 1;
}

void motor_get_command_state(int32_t *requested, int32_t *sent,
                             uint32_t *age_ms, uint32_t *count,
                             uint16_t *hold_ms, uint16_t *hysteresis,
                             uint8_t *enabled)
{
    uint32_t now = get_tick();

    if (requested != 0) *requested = requested_target_pulse;
    if (sent != 0) *sent = last_target_pulse;
    if (age_ms != 0) {
        *age_ms = last_target_valid ? (now - last_target_time) : 0U;
    }
    if (count != 0) *count = target_command_count;
    if (hold_ms != 0) *hold_ms = target_hold_ms;
    if (hysteresis != 0) *hysteresis = target_hysteresis_pulse;
    if (enabled != 0) *enabled = motor_enabled_state;
}
