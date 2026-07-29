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

/* 电机地址 */
#define MOTOR_ADDR      0x01

/* 快速位置模式参数 (一次设置, 重复使用) */
#define POS_VEL_RPM     300     /* 最高转速 */
#define POS_ACCEL       10      /* 加速度 (0=立即, 越大越平滑) */
#define POS_MODE        2       /* raF: 0=绝对, 1=增量, 2=相对当前位置 */
#define POS_SYNC        0       /* snF: 0=立即执行 */

/* ========== 电机初始化 ========== */

void motor_pos_init(void)
{
    /* 使能电机 */
    Emm_V5_En_Control(MOTOR_ADDR, true, 0);

    /* 快速位置模式: 设运动参数 (后续 QPos_Control 复用) */
    Emm_V5_Set_QPos_Params(MOTOR_ADDR, POS_VEL_RPM, POS_ACCEL, POS_MODE, POS_SYNC);
}

/* ========== 位置指令 ========== */

void motor_move_to(int32_t delta_pulse)
{
    /*
     * delta_pulse: 有符号脉冲数
     *   +    → 正转 (CW)
     *   -    → 反转 (CCW)
     * 相对于电机当前位置 (raF=2)
     * 16 细分下 3200 脉冲 = 360°
     */
    Emm_V5_QPos_Control(MOTOR_ADDR, delta_pulse);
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
    /* 运行时改变速度/加速度, 不影响已设置的 raF/snF */
    Emm_V5_Set_QPos_Params(MOTOR_ADDR, rpm, acc, POS_MODE, POS_SYNC);
}
