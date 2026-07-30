"""
MaixCam2 — 水管钢珠检测 (YOLO11 版)

流程:
  1. YOLO11 模型检测钢珠
  2. 取球心 X 坐标 (像素)
  3. α-β 滤波器 (位置+速度平滑)
  4. 串口输出 P{xxx}V{xxx}C{x}\\n

串口输出 (UART4) 格式:
  P{xxx}V{xxx}C{x}\\n
  例: P320V045C9\\n   像素X=320, 速度45px/s, 置信度9
       P---V---C0\\n   未检测到

STM32 以 320 为中心, 球偏右→CW升高管口→球向左滚

接线:
  MaixCam A21(TX4) → STM32 PB11(RX3)
  MaixCam A22(RX4) → STM32 PB10(TX3)
  波特率 115200
"""

from maix import app, camera, display, image, nn, uart, pinmap, time, err
import math

# ==================== 配置 ====================

# YOLO11 模型路径
MODEL_PATH = "/root/test/best.mud"
CONF_TH = 0.5      # 检测置信度阈值
IOU_TH  = 0.45

# α-β 滤波器参数
ALPHA = 0.5    # 位置置信度 (0~1, 越大越跟随测量)
BETA  = 0.2    # 速度置信度 (0~1, 越大速度响应越快)

# 像素→厘米标定 (不再使用, 直接发像素坐标)
# 保留变量仅用于调试显示
PX_PER_CM = 12.0

# 串口
UART_BAUD = 115200

# 发送间隔 & 超时
TX_INTERVAL_MS = 20         # 50Hz
NO_TARGET_TIMEOUT_MS = 200

# ==================== 串口初始化 ====================

err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"), "set A21 failed")
err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"), "set A22 failed")
serial = uart.UART("/dev/ttyS4", UART_BAUD)


def send_coord(pos_01mm, vel_01mm, confidence):
    if confidence == 0:
        serial.write(b"P---V---C0\n")
    else:
        p = pos_01mm if pos_01mm >= 0 else 0
        v = vel_01mm if vel_01mm >= 0 else 0
        serial.write(f"P{p:03d}V{v:03d}C{confidence}\n".encode())


# ==================== α-β 滤波器 ====================

class ABFilter:
    def __init__(self, alpha=ALPHA, beta=BETA):
        self.a = alpha
        self.b = beta
        self.x = 0.0
        self.v = 0.0
        self.valid = False

    def predict(self, dt=1.0):
        if not self.valid:
            return
        self.x = self.x + self.v * dt

    def update(self, z, dt=1.0):
        if not self.valid:
            self.x = z
            self.v = 0.0
            self.valid = True
            return

        x_pred = self.x + self.v * dt
        r = z - x_pred
        self.x = x_pred + self.a * r
        self.v = self.v + self.b * r / dt

    def reset(self):
        self.valid = False
        self.x = 0.0
        self.v = 0.0

    def get(self):
        return self.x, self.v, self.valid


# ==================== 初始化 ====================

print(f"[YOLO] 加载模型: {MODEL_PATH}")
detector = nn.YOLO11(model=MODEL_PATH, dual_buff=True)

cam = camera.Camera(detector.input_width(), detector.input_height(),
                    detector.input_format())
disp = display.Display()

ab = ABFilter()

frame_count = 0
fps_t = time.ticks_ms()
fps_display = 0.0
last_tx_time = 0
last_detect_time = 0

# 取画面中心 X 作为目标位置 (水管轴线中心)
center_x = detector.input_width() / 2
center_y = detector.input_height() / 2

print(f"[YOLO] 分辨率: {detector.input_width()}x{detector.input_height()}")
print(f"[YOLO] 中心 X: {center_x:.0f}")
print(f"[YOLO] PX_PER_CM: {PX_PER_CM}")

# ==================== 主循环 ====================

while not app.need_exit():
    img = cam.read()
    now = time.ticks_ms()
    frame_count += 1

    # --- FPS ---
    if frame_count % 30 == 0:
        dt_ms = time.ticks_ms() - fps_t
        fps_display = 30000.0 / max(1, dt_ms)
        fps_t = time.ticks_ms()

    # --- YOLO 检测 ---
    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    pos_px = 0
    vel_px = 0
    conf = 0
    ball_cx = -1
    ball_cy = -1

    for obj in objs:
        # 取检测到的第一个目标作为钢珠
        ball_cx = obj.x + obj.w / 2
        ball_cy = obj.y + obj.h / 2
        conf = int(obj.score * 9)
        if conf > 9:
            conf = 9

        # 画框
        img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED)
        img.draw_cross(int(ball_cx), int(ball_cy), color=image.COLOR_RED,
                       size=5, thickness=1)
        break  # 只取第一个检测结果

    if conf > 0:
        # 直接发像素坐标, 不做 cm/mm 转换
        dt_frame = (now - last_detect_time) / 1000.0
        if dt_frame < 0.001 or dt_frame > 0.1:
            dt_frame = 0.02

        ab.predict(dt_frame)
        ab.update(ball_cx, dt_frame)
        x_filt, v_filt, valid = ab.get()

        pos_px = int(x_filt)
        # Keep signed velocity: PD damping must oppose both left and right motion.
        vel_px = int(v_filt)
        if pos_px > 639: pos_px = 639
        if pos_px < 0:   pos_px = 0
        if vel_px > 999:  vel_px = 999
        if vel_px < -999: vel_px = -999

        last_detect_time = now

    # --- 串口发送 50Hz ---
    if now - last_tx_time >= TX_INTERVAL_MS:
        last_tx_time = now
        if conf > 0 and (now - last_detect_time) < NO_TARGET_TIMEOUT_MS:
            send_coord(pos_px, vel_px, conf)
        else:
            send_coord(0, 0, 0)
            ab.reset()

    # --- 参考线 ---
    img.draw_line(0, int(center_y), detector.input_width() - 1, int(center_y),
                  color=image.COLOR_GREEN, thickness=1)
    img.draw_circle(int(center_x), int(center_y), 4,
                    color=image.COLOR_YELLOW, thickness=2)

    # --- 调试信息 ---
    info = f"FPS:{fps_display:.0f} C:{conf}"
    if conf > 0:
        info += f" P:{pos_px} V:{vel_px}"
    img.draw_string(4, 4, info, color=image.COLOR_GREEN, scale=1)

    disp.show(img)
