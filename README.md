# 2026 电赛 H 题：车载单轴水管钢球平衡系统

本仓库正在开发一个基于 **MaixCam + STM32F103 + 张大头 X42S 闭环步进电机**
的单轴钢球位置控制系统，目标是完成 2026 电赛 H 题“车载平衡滚球运动控制系统”。

如果你是一个完全没有历史上下文的新对话，请先完整阅读：

1. [HANDOFF.md](HANDOFF.md)：当前任务、已完成工作、阻塞点、安全要求和下一步操作。
2. [调试记录_2026H_2026-07-30.md](调试记录_2026H_2026-07-30.md)：全部实机测试数据、故障分析和串口协议。
3. [STM32/APP/DEBUG_UART_PROTOCOL.md](STM32/APP/DEBUG_UART_PROTOCOL.md)：COM11 在线调参命令。

## 当前一句话状态

诊断版 V2 已经通过 ARMCC 全量编译并烧录到 STM32，但烧录后 COM11 暂无输出，
需要用户在钢球已取出的状态下按一次 STM32 复位键，然后才能继续读取
`STOP / GET / MPOS` 做无动作验证。

## 系统结构

```text
MaixCam YOLO 检测
    │  P{位置}V{速度}C{置信度}
    ▼
STM32F103 USART3
    │  视觉防跳、20 ms 控制、PD/PI
    ▼
STM32F103 USART1
    │  X42S 绝对位置命令
    ▼
X42S 闭环步进电机 → 水管倾角 → 钢球运动

PC COM11 ↔ USB-TTL ↔ STM32 USART2
    在线调参、遥测、停止、零点和电机诊断
```

## 主要目录

当前协作仓库已整理为只保留一个 STM32/Keil 工程；历史电机测试工程
`电机测试位置模式/` 已在删除前由 Git 保存，随后从协作分支移除。

```text
.
├── README.md
├── HANDOFF.md
├── 调试记录_2026H_2026-07-30.md
├── maixcam/
│   └── maixcam_ball_x.py
└── STM32/
    ├── APP/
    │   ├── balance_control.c/.h
    │   ├── debug_uart.c/.h
    │   ├── DEBUG_UART_PROTOCOL.md
    │   ├── maixcam_uart_receive.c
    │   ├── systick_timer.c
    │   └── zdt_motor_cmd.c
    ├── USER/
    │   └── main.c
    └── STM32F103_串口通讯__位置模式/
        └── PRJ/
            └── STM32_UART_CMD.uvprojx
```

## 当前安全约束

- 固件上电默认 `RUN=0`，不得改成自动闭环启动。
- 不得在上电时自动执行 `MZERO`。
- 钢球在管内时禁止使用 `MACC 0`。
- 任何运动测试前先发送 `STOP`，异常和退出路径也必须发送 `STOP`。
- `MPOS`、`MOVE`、`MZERO`、电机参数修改只能在 `RUN=0` 时执行。
- 编译成功、烧录成功不代表钢球控制指标已经通过。

## 当前已完成

- 已读取本地 2026 H 题四页材料并提取任务约束。
- 已完成 MaixCam 目标选择、速度符号和丢帧处理改进。
- 已验证静态中心视觉坐标稳定在 `x=319~320`。
- 已完成 X42S 方向、位置反馈、加速度和轨迹延迟测试。
- 已删除每次 STM32 复位自动重设电机零点的错误逻辑。
- 已建立 COM11 在线调参与 10 Hz 遥测。
- 已完成诊断版 V2：
  - 保留提前反向制动；
  - 20 ms 样本保持控制；
  - `MHOLD/MHYST` 电机命令过滤；
  - `req/sent/mage/mcnt/dt/valid` 增强遥测。
- V2 ARMCC 5.06 全量重建：`0 Error(s), 0 Warning(s)`。
- 清理并迁移到协作副本后再次全量重建：`0 Error(s), 0 Warning(s)`。
- V2 烧录日志：`Erase Done / Programming Done / Verify OK`。
- 已建立协作分支 `agent/ball-balance-v2-cleanup`，并清理重复的旧 Keil 工程。

## 当前尚未完成

- V2 复位后的 COM11 和 `MPOS` 实机验证。
- 水管真实水平零点的正式标定与掉电恢复。
- 左右方向的像素/厘米标定。
- 中心、`+5 cm`、`-5 cm` 和任意目标的闭环验收。
- `≤5 s` 到达和 `≤1 cm` 误差指标验证。
- 车辆加速、制动、转弯扰动补偿。
- MaixCam 全程视频保存。
- 协作分支已经推送；草稿 PR 尚未创建（GitHub 应用无 PR 写权限，且本机 `gh` 登录令牌失效）。

## 下一步只做什么

保持钢球取出，按一次 STM32 复位键。然后从 COM11 依次执行：

```text
STOP
GET
MPOS
```

只有确认 `run=0`、V2 配置正确且 `MPOS` 仍接近烧录前的 `raw=2`，才进入后续
无球 `MOVE` 测试。完整步骤见 [HANDOFF.md](HANDOFF.md)。
