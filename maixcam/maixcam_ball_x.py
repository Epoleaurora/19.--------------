"""
MaixCam2 — 水管钢珠检测 (达尔闻方案)

流程:
  1. ROI 裁剪 (只拍水管区域, 320×120)
  2. 水管边缘检测 → 确定参考轴线
  3. 球检测 (Canny + 轮廓圆度筛选 + 椭圆拟合)
  4. 球心投影到轴线 → 1D 位置 x
  5. α-β 滤波器 (位置+速度平滑)
  6. 像素→厘米标定

串口输出 (UART4):
  P{xxx}V{xxx}C{x}\\n
  例: P0123V0045C9\\n   位置 12.3cm, 速度 4.5cm/s, 置信度 9
       P---V---C0\\n     未检测到

接线:
  MaixCam A21(TX4) → STM32 PB11(RX3)
  MaixCam A22(RX4) → STM32 PB10(TX3)
  波特率 115200
"""

from maix import app, camera, display, image, uart, pinmap, time, err, gpio
import cv2
import numpy as np

# ==================== 配置 ====================

# 相机分辨率
CAM_W, CAM_H = 640, 480

# ROI — 只裁水管区域 (x, y, w, h)
# 默认取画面中央水平条带, 根据实际安装位置调整
ROI = (0, 180, 640, 120)  # (x, y, w, h)

# Canny 阈值
CANNY_LOW = 20
CANNY_HIGH = 80

# 圆度阈值 (>0.7 视为圆形)
CIRCULARITY_TH = 0.7

# 轮廓面积/周长下限 (过滤噪点)
MIN_AREA = 30
MIN_PERIM = 30

# α-β 滤波器参数
ALPHA = 0.5    # 位置置信度 (0~1, 越大越跟随测量)
BETA  = 0.2    # 速度置信度 (0~1, 越大速度响应越快)

# 像素→厘米标定
# 水管实际 ~25cm, ROI 中占 ~300px → ~12 px/cm
# 安装后实测修改
PX_PER_CM = 12.0

# 串口
UART_BAUD = 115200

# 发送间隔 & 超时
TX_INTERVAL_MS = 20         # 50Hz 发送
NO_TARGET_TIMEOUT_MS = 200  # 超过此时间无目标 → 发丢失信号

# ==================== 串口初始化 ====================

err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"), "set A21 failed")
err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"), "set A22 failed")
serial = uart.UART("/dev/ttyS4", UART_BAUD)


def send_coord(pos_01mm, vel_01mm, confidence):
    """
    pos_01mm:  位置, 单位 0.1mm  (如 123 = 12.3mm)
    vel_01mm:  速度, 单位 0.1mm/s
    confidence: 0~9
    """
    if confidence == 0:
        serial.write(b"P---V---C0\n")
    else:
        p = pos_01mm if pos_01mm >= 0 else 0
        v = vel_01mm if vel_01mm >= 0 else 0
        serial.write(f"P{p:03d}V{v:03d}C{confidence}\n".encode())


# ==================== α-β 滤波器 ====================

class ABFilter:
    """一维 α-β 滤波器 (位置 + 速度)"""
    def __init__(self, alpha=ALPHA, beta=BETA):
        self.a = alpha
        self.b = beta
        self.x = 0.0       # 滤波后位置 (像素)
        self.v = 0.0       # 滤波后速度 (像素/帧)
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
        r = z - x_pred                # 残差
        self.x = x_pred + self.a * r
        self.v = self.v + self.b * r / dt

    def reset(self):
        self.valid = False
        self.x = 0.0
        self.v = 0.0

    def get(self):
        return self.x, self.v, self.valid


# ==================== 水管轴线检测 ====================

class PipeAxis:
    """
    在 ROI 内检测水管轴线:
      Canny + HoughLinesP → 两条最突出的水平平行线 → 中线作为轴线
    """
    def __init__(self):
        self.initialized = False
        self.angle = 0.0
        self.cx = 0.0
        self.cy = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.len_px = 1.0

    def detect(self, gray_roi, roi_offset):
        """检测水管轴线, 返回是否成功"""
        edges = cv2.Canny(gray_roi, CANNY_LOW, CANNY_HIGH)

        lines = cv2.HoughLinesP(
            edges, rho=1, theta=np.pi / 180,
            threshold=40, minLineLength=80, maxLineGap=20
        )

        if lines is None or len(lines) < 2:
            return False

        # 筛选接近水平的线段 (角度 < 30°)
        horz = []
        for line in lines:
            x1, y1, x2, y2 = line[0]
            dx = x2 - x1
            if abs(dx) < 1:
                continue
            angle = abs(np.arctan2(y2 - y1, dx))
            if angle < 0.5 or angle > np.pi - 0.5:
                horz.append((x1, y1, x2, y2))

        if len(horz) < 2:
            return False

        # 取 y 最高和最低 (水管上下边缘)
        horz.sort(key=lambda l: (l[1] + l[3]) / 2)
        top, bot = horz[0], horz[-1]

        # 计算中线
        ox, oy = roi_offset
        mid_x1 = (top[0] + bot[0]) / 2 + ox
        mid_y1 = (top[1] + bot[1]) / 2 + oy
        mid_x2 = (top[2] + bot[2]) / 2 + ox
        mid_y2 = (top[3] + bot[3]) / 2 + oy

        self.cx = (mid_x1 + mid_x2) / 2
        self.cy = (mid_y1 + mid_y2) / 2
        self.angle = np.arctan2(mid_y2 - mid_y1, mid_x2 - mid_x1)
        self.len_px = np.sqrt((mid_x2 - mid_x1)**2 + (mid_y2 - mid_y1)**2)
        self.origin_x = mid_x1   # 左端
        self.origin_y = mid_y1
        self.initialized = True
        return True

    def project(self, bx, by):
        """将球心投影到轴线, 返回 1D 像素位置"""
        if not self.initialized:
            return -1
        dx = bx - self.origin_x
        dy = by - self.origin_y
        return dx * np.cos(self.angle) + dy * np.sin(self.angle)


# ==================== 球检测 ====================

def detect_ball(gray_roi):
    """
    在 ROI 灰度图中检测钢珠
    返回: (cx, cy, confidence)
      cx, cy: 球心在 ROI 内的像素坐标
      confidence: 0~9, 0=未检测到
    """
    blurred = cv2.GaussianBlur(gray_roi, (5, 5), 0)
    edged = cv2.Canny(blurred, CANNY_LOW, CANNY_HIGH)

    contours, _ = cv2.findContours(edged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_cx, best_cy = None, None
    best_conf = 0
    best_score = 0.0

    for cnt in contours:
        area = cv2.contourArea(cnt)
        perimeter = cv2.arcLength(cnt, True)
        if perimeter < MIN_PERIM or area < MIN_AREA:
            continue

        circularity = 4 * np.pi * area / (perimeter * perimeter)
        if circularity < CIRCULARITY_TH:
            continue

        center, axes, angle = cv2.fitEllipse(cnt)
        cx, cy = center

        conf = int((circularity - CIRCULARITY_TH) / (1.0 - CIRCULARITY_TH) * 9)
        if conf > 9:
            conf = 9

        # 按面积×圆度 取最优
        score = area * circularity
        if score > best_score:
            best_score = score
            best_cx, best_cy = cx, cy
            best_conf = conf

    if best_conf == 0:
        return None, None, 0
    return best_cx, best_cy, best_conf


# ==================== 初始化 ====================

cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
disp = display.Display()

pipe = PipeAxis()
ab = ABFilter()

# 按键 (GPIOA28) 调试视图切换
btn = None
try:
    btn = gpio.GPIO("GPIOA28", gpio.GPIO.IN)
except Exception:
    try:
        btn = gpio.GPIO(28, gpio.GPIO.IN)
    except Exception:
        pass

show_edge = False
btn_last = 1
debounce = 0

# 统计
frame_count = 0
fps_t = time.ticks_ms()
fps_display = 0.0
last_tx_time = 0
last_detect_time = 0
roi_x, roi_y, roi_w, roi_h = ROI

print(f"[ball_x] 达尔闻方案 | ROI={ROI} | PX_PER_CM={PX_PER_CM}")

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

    # --- 按键切换 ---
    if btn is not None:
        btn_val = btn.value()
        if btn_last == 1 and btn_val == 0 and time.ticks_ms() > debounce:
            show_edge = not show_edge
            debounce = time.ticks_ms() + 300
        btn_last = btn_val

    # --- 转 OpenCV ---
    img_cv = image.image2cv(img, False, False)

    # --- ROI 裁剪 ---
    roi_cv = img_cv[roi_y:roi_y + roi_h, roi_x:roi_x + roi_w]
    gray_roi = cv2.cvtColor(roi_cv, cv2.COLOR_BGR2GRAY)

    # --- 水管轴线检测 (首次 + 定期刷新) ---
    if not pipe.initialized or frame_count % 300 == 0:
        pipe.detect(gray_roi, (roi_x, roi_y))

    # --- 球检测 ---
    cx_roi, cy_roi, conf = detect_ball(gray_roi)

    pos_01mm = 0
    vel_01mm = 0

    if conf > 0:
        bx = cx_roi + roi_x
        by = cy_roi + roi_y
        pos_px = pipe.project(bx, by)

        if pos_px >= 0:
            # α-β 滤波 (dt 用实际时间差, 秒)
            dt_frame = (now - last_detect_time) / 1000.0
            if dt_frame < 0.001 or dt_frame > 0.1:
                dt_frame = 0.02

            ab.predict(dt_frame)
            ab.update(pos_px, dt_frame)
            x_filt, v_filt, valid = ab.get()

            # 像素/秒 → cm/s → 0.1mm/s
            pos_cm = x_filt / PX_PER_CM
            vel_cm_s = v_filt / PX_PER_CM
            pos_01mm = int(pos_cm * 10)
            vel_01mm = int(abs(vel_cm_s) * 10)
            if pos_01mm > 999:
                pos_01mm = 999
            if vel_01mm > 999:
                vel_01mm = 999

            last_detect_time = now

    # --- 串口发送 50Hz ---
    if now - last_tx_time >= TX_INTERVAL_MS:
        last_tx_time = now
        if conf > 0 and (now - last_detect_time) < NO_TARGET_TIMEOUT_MS:
            send_coord(pos_01mm, vel_01mm, conf)
        else:
            send_coord(0, 0, 0)
            ab.reset()

    # ============ 调试画面 ============

    if show_edge:
        # 全屏边缘图
        gray_full = cv2.cvtColor(img_cv, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray_full, (5, 5), 0)
        edged = cv2.Canny(blurred, CANNY_LOW, CANNY_HIGH)
        edge_rgb = cv2.cvtColor(edged, cv2.COLOR_GRAY2BGR)
        img_show = image.cv2image(edge_rgb, False, False)
        img_show.draw_string(4, 4, "EDGE VIEW - press btn to exit",
                             image.COLOR_RED, scale=1)
        disp.show(img_show)
        continue

    # --- 绘制 ROI ---
    img.draw_rect(roi_x, roi_y, roi_w, roi_h, image.COLOR_BLUE, 1)

    # --- 绘制水管轴线 ---
    if pipe.initialized:
        hw = pipe.len_px / 2
        a = pipe.angle
        x1 = int(pipe.cx - hw * np.cos(a))
        y1 = int(pipe.cy - hw * np.sin(a))
        x2 = int(pipe.cx + hw * np.cos(a))
        y2 = int(pipe.cy + hw * np.sin(a))
        img.draw_line(x1, y1, x2, y2, image.COLOR_YELLOW, 1)

    # --- 绘制球 ---
    if conf > 0:
        bx = int(cx_roi + roi_x)
        by = int(cy_roi + roi_y)
        img.draw_cross(bx, by, image.COLOR_RED, 5, 1)
        # ROI 内画椭圆
        cv2.ellipse(roi_cv, ((int(cx_roi), int(cy_roi)), (12, 10), 0),
                    (0, 255, 0), 1)

    # --- 信息叠加 ---
    info = f"fps:{fps_display:.0f} C:{conf}"
    if conf > 0:
        info += f" P:{pos_01mm} V:{vel_01mm}"
    img.draw_string(4, 4, info, image.COLOR_GREEN, scale=1)
    img.draw_string(4, 22, "USR btn: edge view", image.COLOR_RED)
    pstate = "OK" if pipe.initialized else "--"
    img.draw_string(4, 40, f"pipe:{pstate} {PX_PER_CM:.1f}px/cm",
                    image.COLOR_BLUE, scale=1)

    disp.show(img)
