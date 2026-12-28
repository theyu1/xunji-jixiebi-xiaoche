# CanMV K230 联机视觉脚本（无板载 LCD 精简防卡顿版）
# 仅响应 STM32 发来的 CRC16 校验指令帧 (BB 66 mode color token crc16)

# True  = 连接电脑 CanMV IDE 调试看实时画面（已自动限频，不拖垮帧率）
# False = 脱机保存到开发板 /sdcard/main.py 上车实跑（零显示开销，最高帧率）
IDE_PREVIEW = True
# IDE 待机(mode=0)时是否实时预览扫码效果（不发串口，不影响联机）
IDE_QR_PREVIEW = True
# IDE 待机时单独测试找色块：改为 1=红 / 2=绿 / 3=蓝；设为 0 则测二维码
IDE_TEST_COLOR = 0

CP2_SIDE = "R"  # L=车左侧, R=车右侧；联机时由 STM32 mode 4/5 自动切换
# 裁剪右边界至 x=420 (40+380)，避开画面右侧的机械臂自身蓝/绿零件
CP2_ROIS = {"L": (40, 140, 380, 200), "R": (40, 140, 380, 200)}
# 【现场微调】夹爪正对料箱正中时，该料箱在画面中的参考像素中心 (u, v)
CP2_REF_CX = {"L": 315, "R": 320}
CP2_REF_CY = {"L": 245, "R": 245}
COLOR_ROI = CP2_ROIS[CP2_SIDE]

# 扫码裁剪区：避开右侧机械臂本体，像素量减少约 48%，大幅提升解码帧率
QR_ROI = (30, 30, 400, 400)

# IDE 预览推流限频(ms)：避免 USB 通道被 640x480 塞爆导致 CanMV IDE 卡顿/未响应
IDE_SHOW_ACTIVE_MS = 250
IDE_SHOW_IDLE_MS = 150
PRINT_PERIOD_MS = 800

# 【现场必调！】红 / 绿 / 蓝三色料箱 LAB 阈值: (L_min, L_max, A_min, A_max, B_min, B_max)
COLOR_THRESHOLDS = {
    1: [(25, 85,  28, 127,  10,  90)],   # 1 = 红色料箱
    2: [(16, 85, -80,  -9,  -1,  70)],   # 2 = 绿色料箱
    3: [(20, 80, -30,  30, -85, -22)],   # 3 = 蓝色料箱
}

CONFIRM = 2
WINDOW = 5
WINDOW_MS = 1800
NAMES = ("NONE", "RED", "GREEN", "BLUE")
ORDERS = {
    "RED": 1, "R": 1, "1": 1, "红": 1, "红色": 1,
    "GREEN": 2, "G": 2, "2": 2, "绿": 2, "绿色": 2,
    "BLUE": 3, "B": 3, "3": 3, "蓝": 3, "蓝色": 3,
}

import os, time, gc


def text_of(x):
    if isinstance(x, (bytes, bytearray)):
        try:
            x = bytes(x).decode("utf-8")
        except (UnicodeError, ValueError):
            return ""
    return x.strip() if isinstance(x, str) else ""


def parse_qr_color(raw):
    key = raw.strip().upper()
    if key in ORDERS:
        return ORDERS[key]
    if "RED" in key or "红" in raw:
        return 1
    if "GREEN" in key or "绿" in raw:
        return 2
    if "BLUE" in key or "蓝" in raw:
        return 3
    return 0


# 每帧只跑一次 find_qrcodes()：
# - 非显示帧直接原地(in_place=True)处理 img，零拷贝零堆内存分配，彻底避免 GC 卡顿；
# - 搜索态漏检 1 帧立刻切下一通道(4 帧扫完一轮)，命中后锁定通道(连续漏检 3 帧才释放)。
SCREEN_BG = [(25, 100, -12, 53, -22, 44)]


class Reader:
    def __init__(self):
        self.modes = ["RAW", "BLUE", "RED", "WHITE"]
        self.use_roi = True
        self.reset()

    def reset(self):
        self.index = 0
        self.miss = 0
        self.locked = False

    def _find(self, frame):
        if self.use_roi:
            try:
                return frame.find_qrcodes(roi=QR_ROI)
            except TypeError:
                self.use_roi = False
        return frame.find_qrcodes()

    def read(self, img, in_place=True):
        if not self.modes:
            return [], "NONE", 0, 0
        method = self.modes[self.index]
        ox = 0
        oy = 0
        if method == "RAW":
            codes = self._find(img)
        elif in_place:
            try:
                if method == "BLUE":
                    img.b_and((0, 0, 255))
                elif method == "RED":
                    img.b_and((255, 0, 0))
                else:
                    img.binary(SCREEN_BG)
                codes = self._find(img)
            except Exception as err:
                print("[QR] disabled", method, repr(err))
                self.modes.pop(self.index)
                self.reset()
                return [], "SKIP", 0, 0
        else:
            alt = None
            try:
                if self.use_roi:
                    try:
                        alt = img.copy(roi=QR_ROI)
                        roi_copied = True
                        ox, oy = QR_ROI[0], QR_ROI[1]
                    except TypeError:
                        alt = img.copy()
                        roi_copied = False
                else:
                    alt = img.copy()
                    roi_copied = False
                if method == "BLUE":
                    alt.b_and((0, 0, 255))
                elif method == "RED":
                    alt.b_and((255, 0, 0))
                else:
                    alt.binary(SCREEN_BG)
                codes = alt.find_qrcodes() if roi_copied else self._find(alt)
            except MemoryError:
                gc.collect()
                print("[QR] low memory, retry next frame")
                return [], "MEM", 0, 0
            except Exception as err:
                print("[QR] disabled", method, repr(err))
                self.modes.pop(self.index)
                self.reset()
                return [], "SKIP", 0, 0
            finally:
                if alt is not None:
                    del alt

        if codes:
            self.miss = 0
            self.locked = True
        else:
            self.miss += 1
            limit = 3 if self.locked else 1
            if self.miss >= limit:
                self.miss = 0
                self.locked = False
                self.index = (self.index + 1) % len(self.modes)
        return codes, method, ox, oy


class Scanner:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last = ""
        self.hits = []
        self.n = 0
        self.locked_color = 0
        self.locked_raw = ""

    def step(self, codes, now, latch=False):
        if latch and self.locked_color:
            return ("LOCK", self.locked_raw, self.locked_color, 0)
        if len(codes) > 1:
            self.reset()
            return ("MULTI", "", 0, 0)
        raw = text_of(codes[0].payload()) if codes else ""
        key = raw.upper()
        color = parse_qr_color(raw) if codes else 0
        if codes and not color:
            self.reset()
            return ("UNKNOWN", raw, 0, 0)
        if codes and self.last != key:
            self.reset()
            self.last = key
        self.hits.append(now if codes else None)
        if len(self.hits) > WINDOW:
            self.hits.pop(0)
        valid = [t for t in self.hits if t is not None and
                 0 <= time.ticks_diff(now, t) <= WINDOW_MS]
        self.n = min(CONFIRM, len(valid))
        if not codes:
            if not valid:
                self.reset()
            return ("GAP" if valid else "READY", "", 0, 0)
        if self.n < CONFIRM:
            return ("CHECK", raw, 0, 0)
        if latch:
            self.locked_color = color
            self.locked_raw = raw
        return ("OK", raw, color, time.ticks_diff(now, valid[-CONFIRM]))


# 料箱四重滤波参数（适配 4x4x4cm 正方体）
BLOB_MIN_PIXELS = 350
BLOB_MAX_PIXELS = 65000
BLOB_MIN_AREA = 400
BLOB_MIN_RATIO = 0.45
BLOB_MAX_RATIO = 2.00
BLOB_MIN_DENSITY = 0.40


def get_candidates(img, col_id):
    thresholds = COLOR_THRESHOLDS.get(col_id)
    if not thresholds:
        return [], 0
    blobs = img.find_blobs(
        thresholds,
        roi=COLOR_ROI,
        pixels_threshold=BLOB_MIN_PIXELS,
        area_threshold=BLOB_MIN_AREA,
        merge=True,
        margin=6,
    )
    candidates = []
    if blobs:
        for b in blobs:
            px = b.pixels()
            bw = b.w()
            bh = b.h()
            if bh == 0:
                continue
            ratio = bw / float(bh)
            if px > BLOB_MAX_PIXELS:
                continue
            if not (BLOB_MIN_RATIO <= ratio <= BLOB_MAX_RATIO):
                continue
            if b.density() < BLOB_MIN_DENSITY:
                continue
            candidates.append(b)
    return candidates, len(blobs or [])


PENS = (None, (255, 70, 50), (60, 255, 60), (70, 165, 255))

# CP2 实时色块跟踪器（输出 dx = u - REF_CX, dy = v - REF_CY, bw = 像素宽）
TRACK_MIN_W = 24
TRACK_MAX_W = 180
TRACK_MIN_H = 24
TRACK_MAX_H = 180
TRACK_MIN_PX = 500
TRACK_MAX_PX = 25000
TRACK_HIST = 3


def _median(vals):
    s = sorted(vals)
    return s[len(s) // 2]


class ColorTracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.hist_u = []
        self.hist_v = []
        self.hist_w = []
        self.found = False
        self.dx = 0
        self.dy = 0
        self.bw = 0

    def step(self, img, target_color, draw=False):
        ref_cx = CP2_REF_CX[CP2_SIDE]
        ref_cy = CP2_REF_CY[CP2_SIDE]
        good, n = get_candidates(img, target_color)
        valid = []
        for b in good:
            bw, bh, px = b.w(), b.h(), b.pixels()
            if (TRACK_MIN_W <= bw <= TRACK_MAX_W and
                TRACK_MIN_H <= bh <= TRACK_MAX_H and
                TRACK_MIN_PX <= px <= TRACK_MAX_PX):
                valid.append(b)
        if draw:
            img.draw_rectangle(COLOR_ROI, color=(255, 255, 255), thickness=1)
            img.draw_line(ref_cx, COLOR_ROI[1], ref_cx, COLOR_ROI[1] + COLOR_ROI[3],
                          color=(255, 255, 0), thickness=1)
        if not valid:
            self.reset()
            msg = "%s %s" % (NAMES[target_color], ("FILTER %d" % n) if n else "NONE")
            return [(msg, PENS[target_color])]
        best = max(valid, key=lambda b: (b.pixels(), -abs(b.cx() - ref_cx)))
        self.hist_u.append(best.cx())
        self.hist_v.append(best.cy())
        self.hist_w.append(best.w())
        if len(self.hist_u) > TRACK_HIST:
            self.hist_u.pop(0)
            self.hist_v.pop(0)
            self.hist_w.pop(0)
        u = _median(self.hist_u)
        v = _median(self.hist_v)
        w = _median(self.hist_w)
        self.dx = int(u - ref_cx)
        self.dy = int(v - ref_cy)
        self.bw = int(w)
        self.found = True
        if draw:
            img.draw_rectangle(best.rect(), color=PENS[target_color], thickness=2)
            img.draw_cross(u, v, color=(255, 255, 255), size=8)
        msg = "%s %s dx=%+d dy=%+d w=%d u=%d" % (NAMES[target_color], CP2_SIDE, self.dx, self.dy, self.bw, u)
        return [(msg, PENS[target_color])]


def crc(data):
    c = 65535
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ (0x1021 if c & 0x8000 else 0)) & 65535
    return c


def word(x):
    return bytes((x & 255, (x >> 8) & 255))


def packet(mode, color, token, seq, status, xyz):
    d = bytes((mode, color, token, seq, status))
    for x in xyz:
        d += word(x)
    return b"\xaa\x55" + d + word(crc(d))


class Link:
    def __init__(self):
        self.buf = b""
        self.cmd = (0, 0, 0)
        self.last = None

    def poll(self, port, now):
        # 排空串口 FIFO，防止旧指令堆积导致切模式延迟
        chunks = [self.buf]
        for _ in range(4):
            r = port.read(128)
            if not r:
                break
            chunks.append(bytes(r))
            if len(r) < 128:
                break
        data = b"".join(chunks)
        i = 0
        n = len(data)
        while i + 7 <= n:
            if data[i] == 0xBB and data[i + 1] == 0x66:
                m, c, t = data[i + 2], data[i + 3], data[i + 4]
                if (((m <= 2 and c == 0) or (4 <= m <= 5 and 1 <= c <= 3)) and
                    word(crc(data[i + 2:i + 5])) == data[i + 5:i + 7]):
                    self.cmd = (m, c, t)
                    self.last = now
                    i += 7
                    continue
            i += 1
        self.buf = data[i:][-32:]
        if self.last is None or time.ticks_diff(now, self.last) > 900:
            self.cmd = (0, 0, 0)
        return self.cmd


# 精简状态文本（仅用于 IDE 底部提示栏与串行终端日志）
_PROGRESS = {
    0x80: "POWER UP",
    0x81: "BOOT / HOME",
    0x86: "WAIT LINE UART",
    0x87: "WAIT 8 BLACK",
    0x8C: "LEAVE START BOX",
    0x8D: "TRACK TO CP1",
    0x8E: "TRACK TO CP2",
    0x8F: "ARM / VISION WORK",
    0x90: "DONE / PARKED",
    0x91: "CENTER ROAD",
    0x92: "CP4 DROP OFF",
    0x93: "TO PARK",
}
_BLUE = (55, 165, 255)
_AMBER = (255, 174, 35)
_GREEN = (75, 245, 135)
_RED = (255, 68, 68)


def status_label(mode, token):
    if mode:
        return ("VISION MODE %d" % mode, _BLUE)
    if token >= 0xC0:
        return ("ESTOP / STOP %02d" % (token - 0xC0), _RED)
    if token in _PROGRESS:
        pen = _GREEN if token >= 0x8C else (_BLUE if token == 0x81 else _AMBER)
        return (_PROGRESS[token], pen)
    return ("WAIT STM32", _AMBER)


def main():
    global CP2_SIDE, COLOR_ROI
    from media.sensor import Sensor
    from media.media import MediaManager
    from machine import FPIOA, UART

    Display = None
    screen = False
    if IDE_PREVIEW:
        try:
            from media.display import Display as _Display
            Display = _Display
            Display.init(Display.VIRT, width=640, height=480, to_ide=True)
            screen = True
        except Exception as exc:
            print("IDE preview disabled:", repr(exc))

    pins = FPIOA()
    pins.set_function(9, FPIOA.UART1_TXD, ie=0, oe=1)
    pins.set_function(10, FPIOA.UART1_RXD, ie=1, oe=0)
    port = UART(UART.UART1, 115200)

    cam = Sensor()
    cam.reset()
    cam.set_framesize(width=640, height=480)
    cam.set_pixformat(Sensor.RGB565)
    MediaManager.init()
    cam.run()

    link = Link()
    scan = Scanner()
    reader = Reader()
    tracker = ColorTracker()
    prev = None
    last_tx = None
    last_print = None
    last_show = None
    seq = 0
    dt_max = 0

    try:
        while True:
            os.exitpoint()
            t0 = time.ticks_ms()
            cmd = link.poll(port, t0)
            if cmd != prev:
                if prev is None or cmd[0] or prev[0]:
                    scan.reset()
                    tracker.reset()
                    reader.reset()
                    seq = 0
                    last_tx = None
                    if cmd[0]:
                        # 刚切进识别模式时丢弃 1 帧旧缓冲，避开机械臂刚停稳前的运动模糊
                        cam.snapshot()
                prev = cmd

            mode, color, token = cmd
            show_period = IDE_SHOW_ACTIVE_MS if mode else IDE_SHOW_IDLE_MS
            do_show = screen and (last_show is None or time.ticks_diff(t0, last_show) >= show_period)

            img = cam.snapshot()
            st = 0
            xyz = (0, 0, 0)
            lines = []

            if mode in (1, 2):
                if scan.locked_color:
                    # 本轮 CP1 已确认锁定，不再重复耗 CPU 解码，持续稳发确认帧直到 STM32 切出
                    state, raw, color = "LOCK", scan.locked_raw, scan.locked_color
                    path = "HOLD"
                    st = 1
                else:
                    codes, path, ox, oy = reader.read(img, in_place=(not do_show))
                    state, raw, color, _ = scan.step(codes, time.ticks_ms(), latch=True)
                    st = 1 if color else 0
                    if do_show:
                        for q in codes:
                            qx, qy, qw, qh = q.rect()
                            img.draw_rectangle((qx + ox, qy + oy, qw, qh), color=(80, 255, 120), thickness=2)
                raw_txt = (" [%s]" % raw) if raw else ""
                lines = [(("QR " + state + " " + NAMES[color] + raw_txt + " (" + path + ")"), (255, 230, 85))]
            elif mode in (4, 5):
                CP2_SIDE = "R" if mode == 4 else "L"
                COLOR_ROI = CP2_ROIS[CP2_SIDE]
                lines = tracker.step(img, color, draw=do_show)
                if tracker.found:
                    xyz = (tracker.dx, tracker.dy, tracker.bw)
                    st = 1
            else:
                label, pen = status_label(mode, token)
                lines = [(label, pen), ("", (220, 230, 240))]
                if screen and IDE_TEST_COLOR in (1, 2, 3):
                    COLOR_ROI = CP2_ROIS[CP2_SIDE]
                    clines = tracker.step(img, IDE_TEST_COLOR, draw=do_show)
                    if clines:
                        lines[1] = clines[0]
                elif screen and IDE_QR_PREVIEW:
                    codes, path, ox, oy = reader.read(img, in_place=(not do_show))
                    state, raw, qcol, _ = scan.step(codes, time.ticks_ms(), latch=False)
                    if do_show:
                        for q in codes:
                            qx, qy, qw, qh = q.rect()
                            img.draw_rectangle((qx + ox, qy + oy, qw, qh), color=(80, 255, 120), thickness=2)
                    raw_txt = (" [%s]" % raw) if raw else ""
                    lines[1] = (("QR-TEST " + state + " " + NAMES[qcol] + raw_txt + " (" + path + ")"), (255, 230, 85))

            now = time.ticks_ms()
            tx_period = 50 if mode in (4, 5) else 80
            if mode and (last_tx is None or time.ticks_diff(now, last_tx) >= tx_period):
                seq = (seq + 1) & 255
                data = packet(mode, color, token, seq, st, xyz if st else (0, 0, 0))
                if port.write(data) != len(data):
                    raise OSError("UART short write")
                last_tx = now

            if do_show:
                try:
                    if not mode:
                        ref_cx = CP2_REF_CX[CP2_SIDE]
                        img.draw_rectangle(QR_ROI, color=(80, 200, 255), thickness=1)
                        img.draw_rectangle(COLOR_ROI, color=(255, 255, 255), thickness=1)
                        img.draw_line(ref_cx, COLOR_ROI[1], ref_cx, COLOR_ROI[1] + COLOR_ROI[3],
                                      color=(255, 255, 0), thickness=1)
                    img.draw_rectangle((0, 396, 640, 84), color=(0, 0, 0), fill=True)
                    for i, (t_lbl, t_pen) in enumerate(lines):
                        if t_lbl:
                            img.draw_string_advanced(6, 400 + 30 * i, 20, t_lbl, color=t_pen)
                    Display.show_image(img)
                    last_show = now
                except Exception as exc:
                    screen = False
                    print("IDE display disabled:", repr(exc))

            dt = time.ticks_diff(time.ticks_ms(), t0)
            if dt > dt_max:
                dt_max = dt
            if last_print is None or time.ticks_diff(now, last_print) >= PRINT_PERIOD_MS:
                print("m=%d tok=%d st=%d xyz=%s dt=%dms max=%dms | %s" % (
                    mode, token, st, str(xyz), dt, dt_max,
                    " | ".join(t for t, _ in lines if t)))
                dt_max = 0
                last_print = now
                if hasattr(gc, "mem_free") and gc.mem_free() < 262144:
                    gc.collect()
            if not mode:
                # 待机时留 10ms 给 USB/IDE 处理停止与断开命令，避免 IDE 点停止卡死
                time.sleep_ms(10)
    finally:
        try:
            cam.stop()
        except Exception:
            pass
        try:
            if hasattr(port, "deinit"):
                port.deinit()
        except Exception:
            pass
        try:
            if screen and Display is not None:
                Display.deinit()
        except Exception:
            pass
        try:
            os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
            time.sleep_ms(100)
            MediaManager.deinit()
        except Exception:
            pass


if __name__ == "__main__":
    main()
