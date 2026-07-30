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

static int32_t last_target_pulse = 0;
static uint8_t target_is_valid = 0;

/* 电机地址 */
#define MOTOR_ADDR      0x01

/* 位置模式参数 (运行时可用 motor_set_speed_accel 修改) */
static uint16_t POS_VEL_RPM = 300;   /* 最高转速 */
static uint8_t  POS_ACCEL   = 10;    /* 加速度 */
#define POS_SYNC        0       /* snF: 0=立即执行 */

/* ========== 电机初始化 ========== */

void motor_pos_init(void)
{
    /* 使能电机 */
    Emm_V5_En_Control(MOTOR_ADDR, true, 0);
}

/* ========== 位置指令 (改用完整位置模式, 和电机测试一致) ========== */

void motor_set_zero_here(void)
{
    Emm_V5_Reset_CurPos_To_Zero(MOTOR_ADDR);
    last_target_pulse = 0;
    target_is_valid = 1;
}

void motor_set_target_pulse(int32_t target_pulse)
{
    uint8_t dir = (target_pulse >= 0) ? 0 : 1;
    uint32_t pulses = (target_pulse >= 0) ? target_pulse : -target_pulse;

    if (target_is_valid && target_pulse == last_target_pulse) return;

    Emm_V5_Pos_Control(MOTOR_ADDR, dir, POS_VEL_RPM, POS_ACCEL,
                       pulses, true, POS_SYNC);
    last_target_pulse = target_pulse;
    target_is_valid = 1;
}

void motor_move_to(int32_t target_pulse)
{
    motor_set_target_pulse(target_pulse);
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
    Emm_V5_Read_Sys_Params(MOTOR_ADDR, S_CPOS);

    /* 等待电机响应, 超时 50ms */
    uint32_t timeout = 50000;  /* 粗略延时循环 */
    while (!rxFrameFlag && --timeout);
    if (!timeout) return 0;

    rxFrameFlag = false;

    /* 解析响应: [addr] [0x36] [sign] [d24] [d16] [d8] [d0] [0x6B] */
    if (rxCount < 8 || rxCmd[1] != 0x36) return 0;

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
}

void motor_enable(void)
{
    Emm_V5_En_Control(MOTOR_ADDR, true, 0);
}

void motor_disable(void)
{
    Emm_V5_En_Control(MOTOR_ADDR, false, 0);
}

/* ========== 更新快速位置参数 (运行时可调) ========== */

void motor_set_speed_accel(uint16_t rpm, uint8_t acc)
{
    POS_VEL_RPM  = rpm;  /* 更新速度, 下次 motor_move_to 生效 */
    POS_ACCEL    = acc;
}
