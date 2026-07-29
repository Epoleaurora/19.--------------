"""
MaixCam2 — 水管钢珠检测 + X 坐标发送 (YOLO26)

只管视觉:
  1. YOLO26 检测钢珠
  2. 跟踪器去闪烁
  3. UART4 发送 X{xxx}Y{xxx}\\n

接线:
  MaixCam A21(TX4) → STM32 PB11(RX3)
  MaixCam A22(RX4) → STM32 PB10(TX3)
  波特率 115200
"""

from maix import app, camera, display, image, nn, uart, pinmap, time, err

# ==================== 配置 ====================

MODEL = "/root/models/ball_v5_1024.mud"
MODEL_LOCAL = "ball_v5_1024.mud"
CONF_TH = 0.20
IOU_TH = 0.7

CONFIRM_HITS = 2
COAST_MAX = 8
MATCH_DIST = 55
EMA_ALPHA = 0.5

UART_BAUD = 115200

# ==================== 串口 ====================

err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"), "set A21 failed")
err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"), "set A22 failed")
serial = uart.UART("/dev/ttyS4", UART_BAUD)


def send_coord(cx, cy):
    """发送 X{xxx}Y{xxx}\\n，数值钳位 0~999"""
    if cx < 0:   cx = 0
    if cx > 999: cx = 999
    if cy < 0:   cy = 0
    if cy > 999: cy = 999
    serial.write(f"X{cx:03d}Y{cy:03d}\n".encode())


# ==================== 跟踪器 ====================

class Track:
    __slots__ = ("cx", "cy", "w", "h", "score", "hits", "misses", "confirmed")

    def __init__(self, cx, cy, w, h, score):
        self.cx, self.cy, self.w, self.h, self.score = cx, cy, w, h, score
        self.hits, self.misses, self.confirmed = 1, 0, False


class Tracker:
    def __init__(self):
        self.tracks = []

    def update(self, dets):
        used = [False] * len(dets)
        d2max = MATCH_DIST * MATCH_DIST
        for t in self.tracks:
            best, bestd = -1, d2max
            for i, d in enumerate(dets):
                if used[i]:
                    continue
                dd = (d[0] - t.cx) ** 2 + (d[1] - t.cy) ** 2
                if dd < bestd:
                    bestd, best = dd, i
            if best >= 0:
                d = dets[best]
                used[best] = True
                a = EMA_ALPHA
                t.cx = a * d[0] + (1 - a) * t.cx
                t.cy = a * d[1] + (1 - a) * t.cy
                t.w  = a * d[2] + (1 - a) * t.w
                t.h  = a * d[3] + (1 - a) * t.h
                t.score = d[4]
                t.hits += 1
                t.misses = 0
                if t.hits >= CONFIRM_HITS:
                    t.confirmed = True
            else:
                t.misses += 1
        for i, d in enumerate(dets):
            if not used[i]:
                self.tracks.append(Track(*d))
        self.tracks = [t for t in self.tracks if t.misses <= COAST_MAX]
        return [t for t in self.tracks if t.confirmed]


# ==================== 初始化 ====================

import os
model_path = MODEL if os.path.exists(MODEL) else MODEL_LOCAL

detector = nn.YOLO26(model=model_path, dual_buff=False)
cam = camera.Camera(detector.input_width(), detector.input_height(),
                    detector.input_format())
disp = display.Display()
tracker = Tracker()

W = detector.input_width()
H = detector.input_height()
print(f"[ball_x] model loaded: {W}x{H}")

# ==================== 主循环 ====================

while not app.need_exit():
    img = cam.read()
    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    dets = [(o.x + o.w // 2, o.y + o.h // 2, o.w, o.h, o.score) for o in objs]
    stable = tracker.update(dets)

    # 蓝框 = 原始检测
    for o in objs:
        img.draw_rect(o.x, o.y, o.w, o.h, image.COLOR_BLUE, 1)

    # 绿框 = 跟踪稳定输出
    for t in stable:
        x = int(t.cx - t.w / 2)
        y = int(t.cy - t.h / 2)
        img.draw_rect(x, y, int(t.w), int(t.h), image.COLOR_GREEN, 2)
        img.draw_string(x, max(0, y - 14), f"{t.score:.2f}", image.COLOR_GREEN)

    if stable:
        tgt = max(stable, key=lambda t: t.w * t.h)

        cx = int(tgt.cx)
        cy = int(tgt.cy)

        img.draw_cross(cx, cy, image.COLOR_RED, 8, 2)
        img.draw_string(8, 8, f"X:{cx:03d} Y:{cy:03d}",
                        image.COLOR_GREEN, scale=1)

        send_coord(cx, cy)
    else:
        img.draw_string(8, 8, "no target", image.COLOR_RED, scale=1)
        serial.write(b"X---Y---\n")

    disp.show(img)
