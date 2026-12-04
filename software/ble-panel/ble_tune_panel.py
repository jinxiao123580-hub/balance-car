# -*- coding: utf-8 -*-
# Repository-relative paths; local BLE addresses are supplied via environment.
from pathlib import Path as _ProjectPath
import os as _project_os
_PROJECT_ROOT = _ProjectPath(__file__).resolve().parents[2]

# -*- coding: utf-8 -*-
"""
平衡车蓝牙在线调参面板 + 数据落盘 (JDY-23 / BLE FFE0-FFE1)
==========================================================
- 滑动条 / 数值框实时修改参数（松手即发）
- 收到的每行遥测 + 当时全部参数 -> 实时追加到本地 CSV
- 命令协议见固件 handleBtCommand()：
    P/Kp D/Kd O/平衡点 Z/死区 L/限幅 S/斜坡
    K/speedKp I/speedKi Q/speedDirectKp H/MAX_SPEED_DIRECT_OUTPUT
    N/MAX_SPEED_ANGLE W/SPEED_INTEGRAL_LIMIT F/OUTER_FULL G/OUTER_DISABLE
    T/turnKp U/turnKd R/verticalLoopGain   ?=回显全部
  - 固件已加 WHEEL_TO_HZ_SCALE=4 量纲标定：直投 = Q * speedError * 4（有效增益=Q×4）
  - 面板默认载入 scheme 0 安全基线（2026-11-23 极性修正后 K=+0.10）。
用法：python ble_tune_panel.py

scheme 1 hybrid（WSC 角度环 + cascade 编码器速度/位置环；固件 env:wsc, CONTROL_SCHEME==1）
------------------------------------------------------------------------------------
本面板只改 UI/文案/预设，**不改 BLE 协议**：面板→车仍只发文本命令（P/D/K/I/L/O/SP/MS/? …）。
hybrid 下 WSC 内部速度项关闭（WSC_INTERNAL_VELOCITY_LOOP=0），两套环分工（查 firmware
control/scheme_wsc.h、cascade.cpp 与 balance.cpp 的 scheme1 调用块确认）：
    面板 P (Hz/deg)        → WSC 角度环 Kp_pwm = P / 2.6   （参考 350 ⇔ P=910）
    面板 D (Hz/(deg/s))    → WSC 角度环 Kd_pwm = D / 2.6   （D 通道固件内已带 15ms 低通）
    面板 K / I             → cascade 编码器速度环 speedKp / speedKi（不再走 WSC 的 K×400/I×70）
    面板 N                 → 倾角偏置限幅 MAX_SPEED_ANGLE（外环修正角上限）
    面板 X / Y / M         → cascade 位置环 Kp（X=0 关位置环）/ 修正速度限幅 / 位置死区
    面板 J / E / W / F / G → cascade 速度误差死区门控 / 速度环 Kd / 积分限幅 / 外环权限角
    面板 L (Hz)            → 最终 STEP 频率限幅（直接生效）
    面板 O                 → 平衡点（参考 ZHONGZHI，上电回闪存值；单次改动 ≤0.3°）
    SP / MS                → 速度指令 / 速度指令量程（RAM-only 两字母命令，不写 flash）
    hybrid 不参与控制：Z/S/H/R/B（旧 100Hz 加速度积分链）、T/U（转向环）；保留发送以兼容 scheme 0。
固件 PAR 回显目前不带方案号，因此方案标识是静态标签（不改固件协议）；若将来回显带
SCHEME=n，on_telem 会自动改显示。
"""
import asyncio, sys, csv, os, time, threading, re
from collections import deque
from twin_bridge import ShadowBridge

try:
    import matplotlib
    matplotlib.use("Qt5Agg")
    import matplotlib.font_manager as _fm
    _ok = False
    for _f in ("Microsoft YaHei", "SimHei", "SimSun", "PingFang SC", "Noto Sans CJK SC"):
        try:
            if any(_f.lower() in fn.name.lower() for fn in _fm.fontManager.ttflist):
                matplotlib.rcParams["font.sans-serif"] = [_f, "DejaVu Sans"]
                _ok = True
                break
        except Exception:
            pass
    _fm = None
    matplotlib.rcParams["axes.unicode_minus"] = False
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
    from matplotlib.figure import Figure
    _MPL_OK = True
except Exception:
    _MPL_OK = False

FFE0_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
FFE1_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"
KNOWN_MAC = _project_os.environ.get("BALANCE_CAR_BLE_ADDRESS", "")
# JDY-23 低功耗模式 0 下，串口 10s 无数据会自动再次睡眠。
# keep-alive 间隔须明显小于 10s；发空行(\n)固件直接 return，无回显噪声。
KEEPALIVE_SEC = 3
# 断线后自动重连（BleakClient.connect 正常会抛/置 is_connected=False，靠 guard 轮询触发）
AUTO_RECONNECT = True
# 输出目录（每次开始新录制时生成唯一文件名，避免多实例覆盖同一文件）
OUT_DIR = str(_PROJECT_ROOT / "docs" / "validation" / "recordings")


def make_csv_path():
    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    millis = int((time.time() % 1.0) * 1000.0)
    return os.path.join(
        OUT_DIR, f"ble_tune_log_{stamp}_{millis:03d}_p{os.getpid()}.csv")

# 10Hz 调试帧 G 的列（与固件 sendFastTelemetry 一致）
IMU_HEADERS = ["ms", "reads", "accReady", "gyroReady", "bothReady", "noReady", "statusErrors", "dataErrors", "maxReadUs", "accConf", "gyrConf"]
FAST_HEADERS = ["ms", "pos100", "speed1000", "pitch100", "target100", "finalHz", "manualReq1000", "rxBytes"]

# 遥测列（与固件 sendTelemetry 完整控制链一致，整数缩放）+ 参数列
TELEM_COLS = [
    "ms", "pitch100", "gyro100", "target100",
    "pitchAccelHzPerSec", "rateAccelHzPerSec", "balanceAccelHzPerSec", "spdAng100", "auth1000",
    "motionOffsetHz", "balanceCorrectionHz", "posSpdTarget1000", "mixHz", "limitedHz",
    "finalHz", "turnHz", "speed1000", "raw1000",
    "speedAccel1000", "predSpeed1000", "predDelta1000", "spdDirUnclampedHz",
    "pos100", "posError100", "enc1", "enc2", "m1Hz", "m2Hz", "accPitch100",
    "kalmanBias1000", "gyroIntegAngle100",
    "totalAccel1000", "limitedAccel1000", "integratedSpeedHz",
    "speedError1000", "speedPAngle100", "speedI100",
    "speedAngleUnclamped100", "speedAngleLimited100", "maxAccel1000",
    "rawSpeedEncoderMode",
    "dynamicRx1000", "accelMagErrX1000", "fallStopCount",
    "gyroAbsMax100", "accPitchDevMax100", "balHzAbsMax",
    "kalmanBiasMin1000", "kalmanBiasMax1000",
    "manualReq1000", "manualApplied1000", "manualI1000", "manualTurnReqHz",
    "positionHoldSuspended", "manualNeedsZeroBits", "manualAgeMs", "manualControlMode",
    "jogTarget100", "jogActive", "jogSequence", "jogReason", "positionSourceMode", "jogSpeed1000",
    "jogGoal100", "jogReferenceSpeed1000",
    "jogLeanReq1000", "jogLeanApplied1000", "jogMeanError100", "jogArrivalWindows",
    "jogKp1000000", "jogLimit1000",
    "manualAngleRate1000", "manualAnglePhase", "manualResume1000",
]

# 参数定义: (命令字母, 变量名, 默认值, 最小, 最大, 小数位, 单位, 中文显示名)
# 默认值 = 2026-12-01 回位试调基线（WSC混合）；连接后的车端回显只显示在右侧，
# 不覆盖这些待下发输入值。要 1:1 复刻 WSC 参考工程请点“WSC 参考基线”预设（P=910 D=0 K=0.10 I=0.01 L=1750）。
# hybrid 生效项见下方 PARAM_GROUPS；P/D 进 WSC 角度环，其余（K/I/N/X/Y/M/J/E/W/F/G）由 cascade 解释。
PARAMS = [
    ("P","pitchKp",50.0,0.0,200.0,2,"m/s²/rad","角度反馈"),
    ("D","pitchKd",1.0,0.0,50.0,2,"m/s²/(rad/s)","角速度反馈"),
    ("O","balanceAngleOffset",1.0,-30.0,30.0,2,"°","机械平衡点"),
    ("L","limitHz",9999.0,0.0,20000.0,0,"Hz","最大STEP频率"),
    ("S","maxWheelAccel",4.0,0.01,10.0,2,"m/s²","最大轮加速度"),
    ("K","velocityKp",6.8755,0.0,50.0,4,"°/(m/s)","速度P→倾角"),
    ("I","velocityKi",6.8755,0.0,50.0,4,"°/m","速度I→倾角"),
    ("N","maxSpeedAngle",3.0,0.1,10.0,2,"°","倾角修正上限"),
    ("X","positionKp",1.0,0.0,10.0,3,"1/s","位置纠偏（0=关闭）"),
    ("Y","maxReturnSpeed",50.0,0.0,112.0,2,"mm/s","最大回位速度"),
    ("M","positionTolerance",0.1,0.0,100.0,2,"mm","位置容差"),
    ("T","turnKp",0.0,-10000.0,10000.0,1,"Hz/°","转向P"),
    ("U","turnKd",0.0,-10000.0,10000.0,1,"Hz/(°/s)","转向D"),
]
SCHEME1_BANNER = "控制方案：位置 → 速度PI → 动态倾角 → 直立PD → STEP"
SCHEME1_BANNER_SUB = "K/I根据速度误差连续调整倾角 · N限制修正幅度 · O为机械基准 · P/D直立控制"
SCHEME1_INVALID = ()
PARAM_GROUPS = (
    ("① 平衡与速度反馈",("P","D","O","K","I","N")),
    ("② 位置与运动范围",("X","Y","M","MS")),
    ("③ 执行器与转向",("S","L","T","U")),
)
# 两字母 RAM-only 速度指令项：固件 cmd.cpp 的 SP/MS（不随 ? 单字母回显、不写 flash/CSV）。
# 字段同 PARAMS：命令、变量名、默认值、最小、最大、小数位、单位、中文显示名。
RAM_CMDS = (
    ("MS", "MAX_TARGET_FORWARD_SPEED", 10.8, 0.5, 60.0, 1, "count/50ms", "SP 量程（速度指令总上限）"),
    ("SP", "speedCmd", 0.0, -60.0, 60.0, 2, "count/50ms（+后退/−前进）", "速度指令 SP（+后退/−前进）"),
)
# 预设按钮：按钮名 -> ((命令字母, 数值), ...)。点一下只发已有文本命令，末尾自动 ? 回读。
PRESETS = (
    ("PID初始参数",(("P",50.0),("D",1.0),("K",6.8755),("I",6.8755),("N",3.0),("S",4.0),("X",1.0),("Y",50.0),("M",0.1))),
)

CSV_HEADERS = (["time_s"] + TELEM_COLS +
               [f"{cmd}_{name}" for cmd, name, *_ in PARAMS])


def helper_pad_telem(fields):
    """把遥测数值字段(parts[1:])补齐/截断到当前遥测列数，缺的补空串。"""
    n = len(TELEM_COLS)
    if len(fields) == n:
        return fields
    out = list(fields)
    if len(out) < n:
        out.extend([""] * (n - len(out)))
    else:
        out = out[:n]
    return out


class BleClient:
    def __init__(self):
        self.loop = None
        self.client = None
        self.handle = None
        self.recv_cb = None   # (rawline)->None
        self.conn_cb = None   # (str)->None
        self._wanted = False      # 用户期望保持连接(连接成功后置True, 主动断开置False)
        self._connecting = False  # 正在连接/重连 (防止并发)
        self._send_lock = None
        self._rxbuf = b""     # 跨 notify 帧组装整行

    def start(self):
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        asyncio.set_event_loop(self.loop)
        self.loop.create_task(self._idle())
        self.loop.create_task(self._guard())
        self.loop.run_forever()

    async def _idle(self):
        while True:
            await asyncio.sleep(86400)

    async def _guard(self):
        """保活 + 断线自动重连（与 is_connected 轮询解耦，防止 GATT 卡死）。"""
        while True:
            await asyncio.sleep(KEEPALIVE_SEC)
            if not self._wanted or self._connecting:
                continue
            cur = self.client
            if cur is None:
                continue
            try:
                up = cur.is_connected
            except Exception:
                up = False
            if up and self.handle is not None:
                # keep-alive：JDY-23 低功耗模式 0 串口 10s 无数据会睡眠。
                # 发空行 \n 固件直接 return；同时保持 BLE 链路有流量。
                try:
                    await cur.write_gatt_char(self.handle, b"\n")
                except Exception:
                    pass  # 失败会被下一次轮询的 is_connected 捕获
            elif AUTO_RECONNECT:
                self._reconnect()

    async def connect(self):
        from bleak import BleakScanner, BleakClient
        if self._connecting:
            return False
        self._connecting = True
        try:
            if self.conn_cb: self.conn_cb("扫描中…")
            devs = await BleakScanner.discover(timeout=8.0)
            device = None
            for d in devs:
                u = str(getattr(d, "metadata", {}).get("uuids", ""))
                if d.address == KNOWN_MAC or "ffe0" in u.lower():
                    device = d; break
            if device is None:
                for d in devs:
                    if "jdy" in (d.name or "").lower():
                        device = d; break
            if device is None:
                if self.conn_cb: self.conn_cb("未找到 JDY-23")
                return False
            if self.conn_cb: self.conn_cb(f"连接 {device.name or device.address}…")
            for at in ("public", "random"):
                try:
                    self.client = BleakClient(device, services=[FFE0_SERVICE_UUID], timeout=30.0, pair=False)
                    await asyncio.wait_for(self.client.connect(), timeout=20.0)
                    if self.client.is_connected:
                        if self.conn_cb: self.conn_cb("已连接 ✓")
                        break
                except Exception as e:
                    if self.conn_cb: self.conn_cb(f"{at}失败 {str(e)[:40]}")
            if not (self.client and self.client.is_connected):
                return False
            target = None
            for svc in self.client.services:
                for ch in svc.characteristics:
                    if ch.uuid.lower() == FFE1_CHAR_UUID:
                        target = ch; break
                if target: break
            if target is None:
                if self.conn_cb: self.conn_cb("未找到 FFE1"); return False
            self.handle = target.handle
            await self.client.start_notify(target.uuid, self._on_data)
            if self.conn_cb: self.conn_cb("已连接 ✓ 请求参数回显…")
            # 连接后自动向固件请求一次参数回显，让面板初值 = 车当前实际参数
            try:
                await self.client.write_gatt_char(self.handle, b"?\n")
            except Exception as e:
                if self.conn_cb: self.conn_cb(f"请求回显失败 {str(e)[:40]}")
            if self.conn_cb: self.conn_cb("已连接 ✓ 遥测流开")
            self._wanted = True
            return True
        finally:
            self._connecting = False

    def _reconnect(self):
        """可重入：直接在新线程里跑 connect()，不阻塞 asyncio guard 循环。"""
        def wrapper():
            try:
                ok = asyncio.run_coroutine_threadsafe(
                    self.connect(), self.loop).result(timeout=35)
                if self.conn_cb:
                    if ok:
                        self.conn_cb("自动重连成功 ✓")
                    else:
                        self.conn_cb("自动重连未成功，继续尝试…")
            except Exception as e:
                if self.conn_cb: self.conn_cb(f"自动重连失败 {str(e)[:40]}")
        threading.Thread(target=wrapper, daemon=True).start()

    def _on_data(self, _c, data):
        try:
            self._rxbuf += bytes(data)
        except Exception:
            return
        # 按换行拆成完整行（遥测和 PAR 回显都以 \n 结尾），残留帧留到下个 notify 再拼
        while b"\n" in self._rxbuf:
            line, self._rxbuf = self._rxbuf.split(b"\n", 1)
            try:
                txt = line.decode("utf-8", errors="ignore")
            except Exception:
                continue
            line_s = txt.strip("\r")
            if line_s and self.recv_cb:
                self.recv_cb(line_s)

    async def send(self, text):
        if self._send_lock is None:
            self._send_lock = asyncio.Lock()
        async with self._send_lock:
            if self.client and self.client.is_connected and self.handle:
                try:
                    # Callable evaluates latest hold state after waiting for other writes.
                    value = text() if callable(text) else text
                    if not value:
                        return False
                    payload = value.encode("utf-8") + b"\n"
                    try:
                        await self.client.write_gatt_char(self.handle, payload, response=True)
                    except Exception:
                        # 部分 JDY-23 固件的特征只支持 write-without-response
                        await self.client.write_gatt_char(self.handle, payload, response=False)
                    return True
                except Exception as e:
                    if self.conn_cb: self.conn_cb(f"发送失败 {str(e)[:40]}")
            return False


# ---------------- GUI ----------------
from PyQt5.QtWidgets import (QApplication, QWidget, QGridLayout, QLabel, QLineEdit,
                             QSlider, QPushButton, QTextEdit, QVBoxLayout, QHBoxLayout,
                             QGroupBox, QComboBox, QSpinBox, QDoubleSpinBox, QCheckBox,
                             QScrollArea, QFrame, QTabWidget)
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QObject, QTimer, QEvent, QCoreApplication, QLibraryInfo
from PyQt5 import __file__ as _qt_package_file

# 部分 Qt 5 环境会把中文安装路径写成问号；在 QApplication 创建前纠正插件目录。
if not _ProjectPath(QLibraryInfo.location(QLibraryInfo.PluginsPath)).is_dir():
    QCoreApplication.setLibraryPaths([str(_ProjectPath(_qt_package_file).parent / "Qt5" / "plugins")])


class Bridge(QObject):
    text = pyqtSignal(str)
    msg = pyqtSignal(str)


class TunePanel(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("平衡车蓝牙调参面板 + 录制 · WSC角度环+编码器速度/位置环 (hybrid)")
        self.ble = BleClient()
        self.bridge = Bridge()
        self.param_val = {}   # cmd -> float sent value
        self.log_lock = threading.RLock()
        self._twin = ShadowBridge(TELEM_COLS, _PROJECT_ROOT / "software/ble-panel/twin.local.json")
        self.csv_f = None
        self.csv_w = None
        self.csv_path = None
        self.fast_f = None
        self.fast_path = None
        self.imu_f = None
        self.imu_path = None
        self.csv_rows = 0
        self.csv_recording = False
        self.csv_error = ""
        # 实时三线图环形缓冲（角度统一换算为度数）。
        # 容量取大（≈ 400s @5Hz），实际显示用按秒的滑动窗口截取，窗口宽度可调。
        self._plot_maxlen = 2000
        self._plot_window_s = 60.0               # 滑动窗口宽度（秒），可用下拉切换
        self._plot_t = deque(maxlen=2000)
        self._plot_pitch = deque(maxlen=2000)   # 滤波后 pitch (pitch100/100)
        self._plot_raw = deque(maxlen=2000)     # 直接测角度 (accPitch100/100)
        self._plot_gyro = deque(maxlen=2000)    # 陀螺仪积分角度（面板本地积分）
        self._plot_target = deque(maxlen=2000)  # 目标角 (target100/100)
        self._position_t = deque(maxlen=2000)
        self._position_actual = deque(maxlen=2000)
        self._position_target = deque(maxlen=2000)
        self._position_target_t = deque(maxlen=2000)
        self._position_target_mm = None
        self._speed_limit_sent = None
        self._gyro_angle = 0.0                 # 陀螺积分累计角 °
        self._gyro_prev_ms = None              # 上一遥测的 ms（用于 dt）
        self._plot_timer = None
        self._turn_value = 0
        self._forward_value = 0
        self._manual_requested = 0.0
        self._manual_applied = 0.0
        self._manual_rate = 0.0
        self._manual_resume = 1.0
        self._car_lean = 0.0          # 车端实际运动倾角 = (target100 - O)/100
        self._car_speed = 0.0         # 车端实测速度 counts/50ms
        self._motion_closed_loop = False   # 车端是否 MOTION=2（速度闭环前后）
        self._firmware_tag = "未知"        # 车端 FW= 回显，用于确认面板/固件是否同版
        self._pid_compatible = False; self._par_seen = False             # 本次连接是否已收到 PAR
        self._param_saved = False          # 车端 PAR 的 SAVED=1/0（参数是否已存进 flash）
        self._param_persist_supported = False   # 固件是否支持 SAVE/LOAD/DEF（PAR 里有 SAVED=）
        self._car_rx_bytes = 0             # 车端累计收到的 BLE 字节（诊断写入通道）
        self._par_retries = 0              # PAR 补问次数
        self._move_supported = False
        self._distance_supported = False
        self._fixed_goal_supported = False
        self._distance_synced = False
        self._distance_id = 0
        self._distance_delta = 0.0
        self._distance_pending = self._distance_active = self._distance_cancel = False
        self._distance_sent_at = 0.0
        self._distance_origin_mm = None
        self._distance_goal_mm = None
        self._car_position_mm = 0.0
        self._distance_status = "等待定距固件回显"
        self._turn_zero_pending = False
        self._turn_future = None
        self._turn_supported = False
        self._last_telemetry = 0.0
        self.build_ui()
        self._refresh_motion_controls()
        QApplication.instance().installEventFilter(self)
        self._turn_timer = QTimer(self)
        self._turn_timer.setInterval(100)
        self._turn_timer.timeout.connect(self.turn_tick)
        self._turn_timer.start()
        self._twin_timer = QTimer(self)
        self._twin_timer.setInterval(1000)
        self._twin_timer.timeout.connect(lambda: self.twin_status.setText(self._twin.status))
        self._twin_timer.start()
        self.bridge.text.connect(self.on_telem)
        self.bridge.msg.connect(self.on_msg)
        self.ble.recv_cb = lambda s: (self._twin.feed(s), self.bridge.text.emit(s))
        self.ble.conn_cb = lambda s: self.bridge.msg.emit(s)
        self.ble.start()
        self.open_csv()
        self.param_val = {cmd: dflt for cmd, _, dflt, *_ in list(PARAMS) + list(RAM_CMDS)}
        self.car_param_val = dict(self.param_val)

    # ---------- UI ----------
    def build_ui(self):
        self.setWindowTitle("平衡车控制台")
        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 12, 14, 12)
        outer.setSpacing(10)
        top = QHBoxLayout()
        self.status = QLabel("未连接")
        self.btn_conn = QPushButton("连接车辆")
        self.btn_conn.clicked.connect(self.do_connect)
        self.btn_ask = QPushButton("刷新状态")
        self.btn_ask.clicked.connect(self.do_ask)
        top.addWidget(self.status, 1)
        top.addWidget(self.btn_conn)
        top.addWidget(self.btn_ask)
        self.btn_twin = QPushButton("实时模型 / 仿真预跑")
        self.btn_twin.clicked.connect(self.open_twin)
        top.addWidget(self.btn_twin)
        self.twin_status = QLabel("等待实时模型")
        top.addWidget(self.twin_status)
        outer.addLayout(top)
        self.tabs = QTabWidget()
        outer.addWidget(self.tabs, 1)
        motion_page, tuning_page, diagnostics_page = QWidget(), QWidget(), QWidget()
        motion, tuning, diagnostics = QVBoxLayout(motion_page), QVBoxLayout(tuning_page), QVBoxLayout(diagnostics_page)
        self.tabs.addTab(motion_page, "运动与曲线")
        self.tabs.addTab(tuning_page, "参数设置")
        self.tabs.addTab(diagnostics_page, "记录与诊断")
        self.tabs.currentChanged.connect(lambda _index: self.stop_motion())

        drive_group = QGroupBox("定距移动")
        drive = QGridLayout(drive_group)
        self.turn_enable = QCheckBox("启用遥控")
        self.turn_enable.toggled.connect(self._remote_toggle)
        self.turn_enable.setEnabled(False)
        self.forward_strength = QDoubleSpinBox()
        self.forward_strength.setDecimals(1)
        self.forward_strength.setRange(0.5, 1000.0)
        self.forward_strength.setSingleStep(0.5)
        self.forward_strength.setValue(50.0)
        self.forward_strength.setSuffix(" mm")
        self.forward_strength.setToolTip("每次从当前位置移动指定距离；默认50mm，到位后保持终点。单次范围0.5～1000mm；速度由行走速度设置，速度PI连续生成目标倾角。需要SPEEDPI=1新版固件。")
        self.forward_strength.setEnabled(False)
        self.forward_button = QPushButton("前进指定距离")
        self.backward_button = QPushButton("后退指定距离")
        self.turn_stop = QPushButton("停止 / 驻车")
        self.turn_stop.setStyleSheet("background:#c62828;color:white;font-weight:bold;")
        self.turn_stop.clicked.connect(self.stop_motion)
        self.drive_mode = QComboBox()
        self.drive_mode.addItems(["定距移动", "速度跟随（按住）"])
        self.travel_speed = QDoubleSpinBox()
        self.travel_speed.setRange(1.0,100.0)
        self.travel_speed.setValue(20.0)
        self.travel_speed.setSuffix(" mm/s")
        self.travel_speed.setToolTip("行走速度量程；车端以40显示mm/s²平滑起步和减速。")
        self.drive_mode.currentIndexChanged.connect(self.on_drive_mode)
        for button, direction in ((self.forward_button, 1), (self.backward_button, -1)):
            button.clicked.connect(lambda _checked=False, d=direction: self.start_distance(d) if self.drive_mode.currentIndex()==0 else None)
            button.pressed.connect(lambda d=direction: self.start_forward(d) if self.drive_mode.currentIndex()==1 else None)
            button.released.connect(lambda: self.stop_forward() if self.drive_mode.currentIndex()==1 else None)
        for button in (self.forward_button, self.turn_stop, self.backward_button):
            button.setMinimumHeight(52)
        drive.addWidget(self.turn_enable, 0, 0)
        drive.addWidget(QLabel("单次距离"), 0, 1)
        drive.addWidget(self.forward_strength, 0, 2)
        drive.addWidget(self.drive_mode, 5, 0)
        drive.addWidget(QLabel("行走速度"), 5, 1)
        drive.addWidget(self.travel_speed, 5, 2)
        drive.addWidget(self.forward_button, 1, 0)
        drive.addWidget(self.turn_stop, 1, 1)
        drive.addWidget(self.backward_button, 1, 2)
        self.jog_apply_status = QLabel("等待连接与实时数据")
        self.jog_apply_status.setWordWrap(True)
        self.motion_mode_label = QLabel("车端模式：未确认")
        self.motion_mode_label.setWordWrap(True)
        self.turn_label = QLabel("点击执行；到位保持，停止或失焦取消")
        self.turn_label.setWordWrap(True)
        drive.addWidget(self.jog_apply_status, 2, 0, 1, 3)
        drive.addWidget(self.motion_mode_label, 3, 0, 1, 3)
        drive.addWidget(self.turn_label, 4, 0, 1, 3)
        motion.addWidget(drive_group)

        steering_group = QGroupBox("转向")
        steering = QHBoxLayout(steering_group)
        self.turn_strength = QSpinBox()
        self.turn_strength.setRange(5, 300)
        self.turn_strength.setValue(150)
        self.turn_strength.setSuffix(" Hz")
        self.turn_left, self.turn_right = QPushButton("按住左转"), QPushButton("按住右转")
        for button, direction in ((self.turn_left, -1), (self.turn_right, 1)):
            button.pressed.connect(lambda d=direction: self.start_turn(d))
            button.released.connect(self.stop_turn)
        steering.addWidget(self.turn_left)
        steering.addWidget(self.turn_right)
        steering.addWidget(QLabel("转向强度"))
        steering.addWidget(self.turn_strength)
        steering.addStretch()
        motion.addWidget(steering_group)

        actions = QHBoxLayout()
        self.btn_all = QPushButton("下发全部待调参数")
        self.btn_all.clicked.connect(self.send_all)
        self.btn_capture = QPushButton("以当前位置驻车")
        self.btn_capture.clicked.connect(self.capture_position)
        self.btn_save = QPushButton("保存车端当前参数")
        self.btn_save.clicked.connect(self.do_save)
        self.btn_load = QPushButton("载入已保存参数")
        self.btn_load.clicked.connect(self.do_load)
        self.btn_def = QPushButton("恢复固件默认参数")
        self.btn_def.clicked.connect(self.do_def)
        self.save_state = QLabel("参数：未同步")
        for widget in (self.btn_all, self.btn_capture, self.btn_save, self.btn_load, self.btn_def):
            actions.addWidget(widget)
        tuning.addLayout(actions)
        tuning.addWidget(self.save_state)
        self.scheme_label = QLabel(SCHEME1_BANNER)
        self.scheme_note = QLabel(SCHEME1_BANNER_SUB)
        self.scheme_note.setWordWrap(True)
        tuning.addWidget(self.scheme_label)
        tuning.addWidget(self.scheme_note)
        directions = QHBoxLayout()
        self.forward_reverse = QCheckBox("前后方向反转")
        self.turn_reverse = QCheckBox("转向方向反转")
        directions.addWidget(self.forward_reverse)
        directions.addWidget(self.turn_reverse)
        directions.addStretch()
        tuning.addLayout(directions)
        o_group = QGroupBox("平衡点微调")
        o_row = QHBoxLayout(o_group)
        self.o_quick_label = QLabel("待调 O：--")
        o_row.addWidget(self.o_quick_label)
        for label, delta in (("−0.1°", -0.1), ("+0.1°", 0.1)):
            button = QPushButton(label)
            button.clicked.connect(lambda _checked=False, d=delta: self.o_quick_delta(d))
            o_row.addWidget(button)
        self.o_quick_spin = QDoubleSpinBox()
        self.o_quick_spin.setDecimals(2)
        self.o_quick_spin.setRange(-10000, 10000)
        self.o_quick_spin.setSingleStep(.01)
        o_row.addWidget(self.o_quick_spin)
        self.btn_o_apply = QPushButton("应用 O")
        self.btn_o_apply.clicked.connect(lambda: self.o_quick_apply(None))
        o_row.addWidget(self.btn_o_apply)
        tuning.addWidget(o_group)
        grid = QGridLayout()
        self.ctrl = {}
        spec_by_cmd = dict({p[0]: p for p in PARAMS}, **{p[0]: p for p in RAM_CMDS})
        ram_cmds = {p[0] for p in RAM_CMDS}
        row = 0
        # hybrid 适配：按 PARAM_GROUPS 分组显示；④ 是 hybrid 不参与控制的参数，灰显并标注，
        # 但仍保留输入框/滑块/发送能力（切回 scheme 0 时照常可用）。
        for group_title, group_cmds in PARAM_GROUPS:
            header = QLabel(group_title)
            header.setStyleSheet("color:#37474f; font-weight:bold; padding-top:6px;")
            grid.addWidget(header, row, 0, 1, 6)
            row += 1
            for cmd in group_cmds:
                cn, name, dflt, lo, hi, dec, unit, disp = spec_by_cmd[cmd]
                invalid = cmd in SCHEME1_INVALID
                ram_only = cmd in ram_cmds
                lab = QLabel(f"{cmd} {disp}" + (f" [{unit}]" if unit else ""))
                lab.setWordWrap(True)
                lab.setMaximumWidth(300)
                lab.setToolTip(f"命令 {cmd} {name}  [{lo}~{hi}{unit}]" + (
                    "  · hybrid 下不参与控制；保留发送能力以兼容 scheme 0" if invalid else
                    ("  · 两字母 RAM-only 命令：不随 ? 回显、不写 flash/CSV" if ram_only else "")))
                if invalid:
                    lab.setStyleSheet("color:#9e9e9e;")
                box = QLineEdit(f"{dflt:.{dec}f}")
                box.setFixedWidth(90)
                if invalid:
                    box.setStyleSheet("color:#9e9e9e;")
                box.editingFinished.connect(lambda cn=cmd: self.commit_box(cn))
                sl = QSlider(Qt.Horizontal)
                scale = 10 ** dec
                sl.setRange(int(round(lo * scale)), int(round(hi * scale)))
                sl.setValue(int(round(dflt * scale)))
                sl.setSingleStep(1)
                sl.sliderReleased.connect(lambda cn=cmd: self.commit_slider(cn))
                sl.valueChanged.connect(lambda v, cn=cmd: self.preview(cn, v))
                cmt = QLabel("")
                cmt.setStyleSheet("color:gray;")
                car = QLabel("车端: --（RAM）" if ram_only else "车端: --")
                car.setMinimumWidth(125)
                car.setStyleSheet("color:#1565c0;")
                grid.addWidget(lab, row, 0)
                grid.addWidget(box, row, 1)
                grid.addWidget(sl, row, 2)
                grid.addWidget(car, row, 3)
                grid.addWidget(cmt, row, 4)
                self.ctrl[cmd] = {"box": box, "sl": sl, "dec": dec,
                                  "lo": lo, "hi": hi, "cmt": cmt, "car": car,
                                  "scale": scale, "dflt": dflt, "ram_only": ram_only}
                row += 1
        grid.setColumnStretch(2, 1)
        # O 快速调整的同步挂在这里：参数行是本方法后半段才建的，
        # 控件组先建好放在运动区下方，信号等 self.ctrl 齐了再接。
        self.ctrl["O"]["box"].textChanged.connect(self._sync_o_quick)
        self._sync_o_quick()
        # 参数表放进滚动区：窗口变矮时只滚动参数，底部日志始终可见
        params_widget = QWidget()
        params_widget.setLayout(grid)
        params_scroll = QScrollArea()
        params_scroll.setWidgetResizable(True)
        params_scroll.setFrameShape(QFrame.NoFrame)
        params_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        params_scroll.setWidget(params_widget)
        tuning.addWidget(params_scroll, 1)

        # ---- 预设按钮（hybrid 适配）：只发已有文本命令，末尾自动 ? 回读 ----
        preset_group = QGroupBox("预设（点一下 = 顺序下发文本命令，末尾自动 ? 回读）")
        preset_row = QGridLayout(preset_group)
        for preset_index, (preset_name, preset_items) in enumerate(PRESETS):
            btn = QPushButton(preset_name)
            btn.setToolTip("发送：" + " ".join(f"{c} {v:g}" for c, v in preset_items) + " ，然后发 ? 回读")
            btn.clicked.connect(lambda _checked=False, pn=preset_name: self.apply_preset(pn))
            preset_row.addWidget(btn, preset_index // 3, preset_index % 3)
        tuning.addWidget(preset_group)

        # 批量文本参数：允许直接粘贴
        # P=850 D=10 O=-0.05 ... 或每行一个“P 850”。
        batch_group = QGroupBox("批量粘贴参数（先解析，确认后再点“下发全部”）")
        batch_layout = QHBoxLayout(batch_group)
        self.batch_input = QTextEdit()
        self.batch_input.setAcceptRichText(False)
        self.batch_input.setPlaceholderText(
            "例如：P=50 D=5 K=6 S=4 X=1 Y=50 M=0.1"
        )
        self.batch_input.setMaximumHeight(72)
        self.btn_parse_batch = QPushButton("解析到输入框")
        self.btn_parse_batch.clicked.connect(self.apply_pasted_params)
        batch_layout.addWidget(self.batch_input, 1)
        batch_layout.addWidget(self.btn_parse_batch)
        tuning.addWidget(batch_group)

        record_row = QHBoxLayout()
        self.record_status = QLabel("录制：准备中")
        self.btn_new_record = QPushButton("开始新录制")
        self.btn_new_record.clicked.connect(self.start_new_recording)
        self.btn_stop_record = QPushButton("停止录制")
        self.btn_stop_record.clicked.connect(self.stop_recording)
        record_row.addWidget(self.record_status, 1)
        record_row.addWidget(self.btn_new_record)
        record_row.addWidget(self.btn_stop_record)
        diagnostics.addLayout(record_row)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setLineWrapMode(QTextEdit.NoWrap)
        diagnostics.addWidget(self.log, 1)
        # 右侧：三线叠加图（图占满右列，不被参数压扁）
        if _MPL_OK:
            from PyQt5.QtCore import QTimer
            # 右列容器：顶部一行 = 滑动窗口宽度控件，下面 = 画布
            right = QVBoxLayout()
            winrow = QHBoxLayout()
            winrow.addWidget(QLabel("显示窗口"))
            self.win_combo = QComboBox()
            self.win_combo.addItem("15 秒", 15.0)
            self.win_combo.addItem("30 秒", 30.0)
            self.win_combo.addItem("60 秒", 60.0)
            self.win_combo.addItem("120 秒", 120.0)
            self.win_combo.addItem("240 秒", 240.0)
            idx = self.win_combo.findData(self._plot_window_s)
            if idx >= 0:
                self.win_combo.setCurrentIndex(idx)
            self.win_combo.currentIndexChanged.connect(self.on_win_change)
            winrow.addWidget(self.win_combo)
            self.plot_mode = QComboBox()
            self.plot_mode.addItem("位置：目标 / 实际")
            self.plot_mode.addItem("姿态与传感器")
            self.plot_mode.currentIndexChanged.connect(self.on_plot_mode)
            winrow.addWidget(self.plot_mode)
            winrow.addStretch()
            right.addLayout(winrow)

            self.fig = Figure(figsize=(7.0, 5.5), dpi=100)
            self.ax = self.fig.add_subplot(111)
            self.line_target, = self.ax.plot([], [], "r-", lw=1.4, label="target 目标角")
            self.line_pitch, = self.ax.plot([], [], "b-", lw=1.4, label="pitch 滤波后")
            self.line_raw, = self.ax.plot([], [], "g-", lw=.9, alpha=.7, label="accPitch 直接测")
            self.line_gyro, = self.ax.plot([], [], "m-", lw=.9, alpha=.7, label="KF输入角(真实,固件400Hz积分)")
            self.ax.axhline(0, color="k", lw=.5)
            # 鼠标悬停：两组注解，固定在图形两上角，各显示对应线的采样 y 值
            self._hover_annot = self.ax.annotate(
                "", xy=(0.97, 0.97), xycoords="axes fraction",
                ha="right", va="top", fontsize=8,
                bbox=dict(boxstyle="round,pad=0.3", fc="lightyellow",
                           ec="0.5", alpha=0.95), zorder=6)
            self._hover_annot.set_visible(False)
            self._hover_annot2 = self.ax.annotate(
                "", xy=(0.03, 0.97), xycoords="axes fraction",
                ha="left", va="top", fontsize=8,
                bbox=dict(boxstyle="round,pad=0.3", fc="lightyellow",
                           ec="0.5", alpha=0.95), zorder=6)
            self._hover_annot2.set_visible(False)
            self.canvas = FigureCanvasQTAgg(self.fig)
            self._hover_annot.figure.canvas.mpl_connect(
                "motion_notify_event", self.on_plot_hover)
            right.addWidget(self.canvas, 1)
            motion.addLayout(right, 1)
            self.ax.set_ylabel("角度 °")
            self.ax.legend(loc="lower left", fontsize=8)
            self.ax.grid(True, alpha=.3)
            self.ax.set_title("目标角 vs 滤波后 vs 直接测 vs 陀螺积分（滑动窗口）")
            self.on_plot_mode(0)
            self._plot_timer = QTimer()
            self._plot_timer.timeout.connect(self.refresh_plot)
            self._plot_timer.start(100)
        else:
            motion.addWidget(QLabel("(未安装 matplotlib，实时图禁用)"))

        scr = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1200, scr.width() - 60), min(850, scr.height() - 80))
        self.setMinimumSize(900, 620)

    # ---------- CSV ----------
    def open_csv(self):
        """打开唯一的新CSV。调用者无需持有log_lock。"""
        with self.log_lock:
            self._close_csv_locked()
            self.csv_path = make_csv_path()
            self.csv_f = open(self.csv_path, "x", newline="", encoding="utf-8")
            # 10Hz 调试帧单独落盘：同名 .fast.csv，列见 FAST_HEADERS
            self.fast_path = os.path.splitext(self.csv_path)[0] + ".fast.csv"
            self.fast_f = open(self.fast_path, "x", newline="", encoding="utf-8")
            self.fast_f.write(",".join(FAST_HEADERS) + "\n")
            self.fast_f.flush()
            self.imu_path = os.path.splitext(self.csv_path)[0] + ".imu.csv"
            self.imu_f = open(self.imu_path, "x", newline="", encoding="utf-8")
            self.imu_f.write(",".join(IMU_HEADERS)+"\n")
            self.imu_f.flush()
            self.csv_w = csv.writer(self.csv_f)
            self.csv_w.writerow(CSV_HEADERS)
            self.csv_f.flush()
            self.csv_rows = 0
            self.csv_error = ""
            self.csv_recording = True
        self.update_record_status()

    def start_new_recording(self):
        try:
            self.open_csv()
            self.log.append("开始新录制：" + os.path.basename(self.csv_path))
        except Exception as exc:
            self.csv_recording = False
            self.csv_error = str(exc)
            self.update_record_status()
            self.log.append("CSV创建失败：" + str(exc))

    def stop_recording(self):
        with self.log_lock:
            self.csv_recording = False
            self._close_csv_locked()
        self.update_record_status()
        self.log.append("CSV录制已停止")

    def update_record_status(self):
        name = os.path.basename(self.csv_path) if self.csv_path else "--"
        size = 0
        try:
            if self.csv_path:
                size = os.path.getsize(self.csv_path)
        except OSError:
            pass
        if self.csv_error:
            self.record_status.setText("录制失败：" + self.csv_error[:45])
            self.record_status.setStyleSheet("color:#c62828;font-weight:bold;")
        elif self.csv_recording:
            self.record_status.setText(
                f"● 录制中 {self.csv_rows}行 {size / 1024.0:.1f}KB · {name}")
            self.record_status.setStyleSheet("color:#2e7d32;font-weight:bold;")
        else:
            self.record_status.setText(f"■ 已停止 {self.csv_rows}行 · {name}")
            self.record_status.setStyleSheet("color:#616161;")

    def record_line(self, raw_line):
        # 遥测行 D,... -> 拆成独立列，末尾附当时全部参数值
        if raw_line.startswith("D,"):
            parts = raw_line.split(",")
            # 严格拒绝截断/混入确认文本的D行，避免污染后续CSV统计。
            if len(parts) not in (50, 57, 58, 64, 66, 72, 75):
                return
            try:
                for value in parts[1:]:
                    float(value)
            except ValueError:
                return
            extra = helper_pad_telem(parts[1:])
            params_pos = [self.car_param_val.get(c, d) for c, d in
                          [(p[0], p[2]) for p in PARAMS]]
            csv_row = [f"{time.time():.3f}"] + extra + \
                      [f"{x}" for x in params_pos]
            with self.log_lock:
                if not self.csv_recording:
                    return
                try:
                    self.csv_w.writerow(csv_row)
                    self.csv_f.flush()
                    self.csv_rows += 1
                    if self.csv_rows == 1 or self.csv_rows % 20 == 0:
                        self.update_record_status()
                except Exception as exc:
                    # 不再静默吞错：停止当前录制并在界面上明确报警。
                    self.csv_recording = False
                    self.csv_error = str(exc)
                    self._close_csv_locked()
                    self.update_record_status()
                    self.log.append("CSV写入失败，录制已停止：" + str(exc))

    def _close_csv_locked(self):
        try:
            if self.csv_f:
                self.csv_f.flush()
                self.csv_f.close()
        except Exception:
            pass
        self.csv_f = None
        self.csv_w = None
        try:
            if self.fast_f:
                self.fast_f.flush()
                self.fast_f.close()
        except Exception:
            pass
        self.fast_f = None

        try:
            if self.imu_f:
                self.imu_f.flush()
                self.imu_f.close()
        except Exception:
            pass
        self.imu_f = None

    def close_csv(self):
        with self.log_lock:
            self.csv_recording = False
            self._close_csv_locked()

    # ---------- 回调 ----------
    def push_plot(self, s):
        """D,... 遥测行 -> 追加四线图缓冲（角度统一为 °）。列缺失时降级而不丢整行。
        紫线(真实KF输入角)由固件在400Hz积分后下发，面板不再做5Hz本地积分，避免漂移。"""
        try:
            parts = s.split(",")
            ms = float(parts[1])
            pitch = float(parts[2]) / 100.0   # pitch100 -> ° 滤波后
            target = float(parts[4]) / 100.0  # target100 -> ° 目标角
            # 预测版新增4列；兼容此前27列和更早26列遥测。
            raw = (float(parts[29]) / 100.0) if len(parts) > 31 else ((float(parts[25]) / 100.0) if len(parts) > 27 else ((float(parts[24]) / 100.0) if len(parts) > 26 else pitch))
            gyro_rate = float(parts[3]) / 100.0  # gyro100 -> °/s 陀螺角速度
            gyi = (float(parts[31]) / 100.0) if len(parts) > 31 else ((float(parts[27]) / 100.0) if len(parts) > 27 else ((float(parts[26]) / 100.0) if len(parts) > 26 else None))
        except Exception:
            return
        t = ms / 1000.0
        # 老固件(无gyroIntegAngle列)本地积分兜底：
        if gyi is None:
            if self._gyro_prev_ms is not None:
                dt = (ms - self._gyro_prev_ms) / 1000.0
                if dt > 0:
                    self._gyro_angle += gyro_rate * dt
            self._gyro_prev_ms = ms
            gyi = self._gyro_angle
        self._plot_t.append(t)
        self._plot_pitch.append(pitch)
        self._plot_target.append(target)
        self._plot_raw.append(raw)
        self._plot_gyro.append(gyi)

    def refresh_plot(self):
        if _MPL_OK and self.plot_mode.currentIndex() == 0:
            if not self._position_t:
                return
            xmax = self._position_t[-1]
            samples = [(t,p) for t,p in zip(self._position_t,self._position_actual)
                       if t >= xmax-self._plot_window_s]
            if not samples:
                return
            ts, actual = zip(*samples)
            reference = [(t,p) for t,p in zip(self._position_target_t,self._position_target)
                         if t >= xmax-self._plot_window_s]
            self.line_pitch.set_data(ts, actual)
            self.line_target.set_data([x[0] for x in reference], [x[1] for x in reference])
            values = list(actual) + [x[1] for x in reference]
            low, high = min(values), max(values)
            pad = max(1.0, (high-low)*.15)
            self.ax.set_ylim(low-pad,high+pad)
            self.ax.set_xlim(xmax-self._plot_window_s,xmax)
            self.canvas.draw_idle()
            return
        if not _MPL_OK or not self._plot_t:
            return
        t = list(self._plot_t)
        # 滑动窗口：只取 [窗口左缘, 最新时间] 内的点，窗口随最新数据向右滑动
        wlen = self._plot_window_s
        xmax = t[-1]
        xmin = xmax - wlen
        # 取窗口内的索引（t 单调递增）
        j = 0
        while j < len(t) and t[j] < xmin:
            j += 1
        ts = t[j:]
        self.line_target.set_data(ts, list(self._plot_target)[j:])
        self.line_pitch.set_data(ts, list(self._plot_pitch)[j:])
        self.line_raw.set_data(ts, list(self._plot_raw)[j:])
        self.line_gyro.set_data(ts, list(self._plot_gyro)[j:])
        # Y 轴只看"滤波后 pitch + 目标角"两条线，忽略 accPitch 直接测/陀螺积分的噪声与尖峰，
        # 避免其他线的瞬时大跳把纵轴撑开、把滤波线压扁。
        focus = list(self._plot_pitch)[j:] + list(self._plot_target)[j:]
        if not focus:
            return
        fmin, fmax = min(focus), max(focus)
        span = (fmax - fmin) or 1.0
        pad = max(0.5, span * 0.15)
        self.ax.set_ylim(fmin - pad, fmax + pad)
        # X 轴固定为窗口宽度，随最新时间滑动；若数据不足窗口宽则贴住左缘
        self.ax.set_xlim(xmax - wlen, xmax)
        try:
            self.ax.relim()
            self.canvas.draw_idle()
        except Exception:
            pass

    def on_win_change(self, idx):
        """滑动窗口宽度下拉切换。"""
        data = self.win_combo.itemData(idx)
        if data is not None:
            self._plot_window_s = float(data)

    def on_plot_mode(self, index):
        position = index == 0
        self.line_target.set_label(("命令终点" if self.drive_mode.currentIndex()==0 else "驻车参考")
                                   if position else "target 目标角")
        self.line_pitch.set_label("实际位置" if position else "pitch 滤波后")
        self.line_raw.set_visible(not position)
        self.line_gyro.set_visible(not position)
        self.line_target.set_data([], [])
        self.line_pitch.set_data([], [])
        self.ax.set_ylabel("位置 mm" if position else "角度 °")
        self.ax.set_title("定距目标与实际位置" if position else "目标角与姿态传感器")
        lines = [self.line_target,self.line_pitch] if position else [self.line_target,self.line_pitch,self.line_raw,self.line_gyro]
        self.ax.legend(handles=lines,loc="lower left",fontsize=8)
        self._hover_annot.set_visible(False)
        self._hover_annot2.set_visible(False)
        self.refresh_plot()

    def on_plot_hover(self, event):
        """鼠标悬停：显示采样点的 y 值。右侧数据(滤波/陀螺)显示在右上，左侧数据(目标/直接测)显示在左上，各成一行。"""
        try:
            if self.plot_mode.currentIndex() == 0:
                return
            if event.inaxes is not self.ax or not self._plot_t:
                for a in (self._hover_annot, self._hover_annot2):
                    if a.get_visible():
                        a.set_visible(False)
                if not (self._hover_annot.get_visible() or self._hover_annot2.get_visible()):
                    self.canvas.draw_idle()
                return
            t = list(self._plot_t)
            # 找离鼠标最近的 x 索引
            idx = min(range(len(t)), key=lambda i: abs(t[i] - event.xdata))
            xv = t[idx]
            def val(line, dq):
                return round(list(dq)[idx], 3) if idx < len(dq) else float("nan")
            # 右侧数据(显示在右上)：target 目标角 + 真实KF输入角(紫)
            right = (f"target 目标角 : {val(self.line_target, self._plot_target):+.3f}°",
                     f"KF输入角(紫) : {val(self.line_gyro, self._plot_gyro):+.3f}°")
            # 左侧数据(显示在左上)：pitch 滤波后 + accPitch 直接测
            left = (f"pitch 滤波后   : {val(self.line_pitch, self._plot_pitch):+.3f}°",
                    f"accPitch 直接测: {val(self.line_raw, self._plot_raw):+.3f}°")
            self._hover_annot.xy = (0.97, 0.97)
            self._hover_annot.set_text("\n".join(right))
            self._hover_annot.set_visible(True)
            self._hover_annot2.xy = (0.03, 0.97)
            self._hover_annot2.set_text("\n".join(left))
            self._hover_annot2.set_visible(True)
            self.canvas.draw_idle()
        except Exception:
            pass

    def on_msg(self, s):
        self.status.setText(s)
        if ("已连接" in s and "✓" in s) or ("自动重连成功" in s):
            if getattr(self, "_twin", None):
                self._twin.new_session()
            self.stop_motion()
            self.turn_enable.setChecked(False)
            self.turn_enable.setEnabled(False)
            self._turn_supported = False
            self._move_supported = self._distance_supported = False
            self._fixed_goal_supported = False
            self._distance_synced = False
            self.forward_button.setEnabled(False)
            self.backward_button.setEnabled(False)
            self.motion_mode_label.setText("车端模式：重新确认中")
            self._last_telemetry = 0.0
            self._manual_requested = self._manual_applied = self._manual_rate = 0.0
            self._manual_resume = 1.0
            self._refresh_motion_controls()
            self._pid_compatible = False; self._par_seen = False
            self._par_retries = 0
            self.run_coro(self.ble.send("?"), "查询固件转向能力")
            self._schedule_par_retry()
        # 连接成功后清空绘图缓冲：避免旧会话与当前会话的数据线接在一起。
        # 每次成功建立/重连连接都会触发 on_msg("已连接 ✓...") 或 ("自动重连成功 ✓...")
        if ("已连接" in s and "✓" in s) or ("自动重连成功" in s):
            self.clear_plot_after_connect()
        self._refresh_motion_controls()

    def _schedule_par_retry(self):
        """连上后 3 s 内没收到 PAR 就再问两次：带宽较满时回显可能被挤掉。"""
        if self._par_seen or self._par_retries >= 3:
            if not self._par_seen:
                self.motion_mode_label.setText(
                    "未收到 PAR：固件可能未升级或回显丢包，点“? 回显”重试")
                self.motion_mode_label.setStyleSheet("color:#c45100;")
            return
        self._par_retries += 1
        QTimer.singleShot(3000, self._par_retry_tick)

    def _par_retry_tick(self):
        if self._par_seen:
            return
        if self._par_retries >= 3:
            self._schedule_par_retry()
            return
        self.run_coro(self.ble.send("?"), "补问固件能力")
        self._schedule_par_retry()

    def clear_plot_after_connect(self):
        """清空实时图缓冲并在图上复位，开启一段新的录制会话。"""
        self._plot_t.clear()
        self._plot_pitch.clear()
        self._plot_raw.clear()
        self._plot_gyro.clear()
        self._plot_target.clear()
        self._position_t.clear()
        self._position_actual.clear()
        self._position_target.clear()
        self._position_target_t.clear()
        self._position_target_mm = None
        self._gyro_angle = 0.0
        self._gyro_prev_ms = None
        # 同一 CSV 文件里分段：在新会话行之前写一行注释做分界，便于事后区分
        with self.log_lock:
            try:
                if self.csv_f:
                    self.csv_f.write("# --- reconnect new session @ %s ---\n" % time.strftime("%H:%M:%S"))
                    self.csv_f.flush()
            except Exception:
                pass
        for ln in (self.line_pitch, self.line_raw, self.line_gyro, self.line_target):
            try:
                ln.set_data([], [])
            except Exception:
                pass
        try:
            self.canvas.draw_idle()
        except Exception:
            pass

    def on_telem(self, s):
        s = s.strip("\r\n")
        if not s:
            return
        if s.startswith("I,"):
            parts=s.split(",")
            if len(parts)==len(IMU_HEADERS)+1 and all(x.isdigit() for x in parts[1:]):
                with self.log_lock:
                    if self.csv_recording and self.imu_f:
                        try:
                            self.imu_f.write(s[2:]+"\n")
                            self.imu_f.flush()
                        except Exception as exc:
                            self.csv_recording=False
                            self.csv_error=str(exc)
                            self._close_csv_locked()
                            self.update_record_status()
            return
        # 10Hz 调试帧：只落盘，不进主 CSV/绘图
        if s.startswith("G,"):
            self._last_telemetry = time.monotonic()
            parts = s.split(",")
            if len(parts) >= 9:
                try:
                    self._car_position_mm = int(parts[2]) / 1080.0
                    self._position_t.append(int(parts[1])/1000.0)
                    self._position_actual.append(self._car_position_mm)
                    self._car_rx_bytes = int(parts[8])
                    self._car_speed = int(parts[3]) / 1000.0
                    self._car_lean = int(parts[5]) / 100.0 - self.car_param_val.get("O", 0.0)
                except ValueError:
                    pass
            if self.fast_f:
                try:
                    self.fast_f.write(s[2:] + "\n")
                    self.fast_f.flush()
                except Exception:
                    pass
            self._refresh_motion_controls()
            return
        # 解析固件 "?" 回显：PAR: P=900.00 D=9.0 O=-2.00 ... -> 同步到面板初值
        if s.startswith("PAR:"):
            self._par_seen = True
            caps = s.split()
            self._pid_compatible = "CTRL=PID_STEP" in caps and "PROFILE=9" in caps
            self._turn_supported = self._pid_compatible and ("TURN=1" in caps or "TURN=2" in caps)
            self._motion_closed_loop = "MOTION=3" in caps
            # 主界面前后使用 SP；旧 ^ 档位通路不再复用。
            self._distance_supported = self._pid_compatible and "DIST=1" in caps and "SPEEDPI=1" in caps and "SPEEDRAMP=1" in caps and "MAXDIST=1000" in caps
            self._fixed_goal_supported = "FIXGOAL=1" in caps
            self._move_supported = self._distance_supported
            if self._distance_supported and self._distance_status == "等待定距固件回显":
                self._distance_status = "就绪，点击执行指定距离"
            # 固件版本标记（FW=yyyyMMdd）：用于一眼确认"面板与固件是否同一版"
            fw = next((c.split("=", 1)[1] for c in caps if c.startswith("FW=")), "")
            self._firmware_tag = fw or "未知"
            # 方案号（可选）：当前固件 PAR 回显不带 SCHEME=，没有就保留静态 scheme 1 标签；
            # 将来固件若回显 SCHEME=n 会自动按真实方案显示（只读，不改协议）。
            scheme_tag = next((c.split("=", 1)[1] for c in caps if c.startswith("SCHEME=")), "")
            self._update_scheme_label(scheme_tag)
            # SAVED=1：车端 RAM 参数与 flash 记录一致；0：改过没存（橙色提示）
            saved = next((c.split("=", 1)[1] for c in caps if c.startswith("SAVED=")), "")
            self._update_saved_state(saved)
            fw_suffix = f" · FW={self._firmware_tag}"
            self.motion_mode_label.setText(("速度PI动态倾角定距就绪 · 默认50mm · 到位保持" if self._move_supported
                                                 else "需烧录速度PI动态倾角固件，前后按钮暂不可用") + fw_suffix)
            self.motion_mode_label.setStyleSheet("" if self._move_supported else "color:#c45100;")
            self.turn_strength.setMaximum(300 if "TURN=2" in caps else 100)
            self.forward_strength.setEnabled(self._move_supported)
            self.forward_button.setEnabled(self._move_supported)
            self.backward_button.setEnabled(self._move_supported)
            self.turn_enable.setEnabled(self._turn_supported or self._move_supported)
            if not (self._turn_supported or self._move_supported):
                self.turn_enable.setChecked(False)
            if not self._move_supported:
                self._forward_value = 0
            if not self.turn_enable.isChecked():
                self.stop_motion()
            self.apply_param_echo(s)
            self._refresh_motion_controls()
            return
        jog_reply = re.fullmatch(r"JOG (\d+) ([01]) (\d+)", s)
        if jog_reply:
            self._update_distance_state(*(int(v) for v in jog_reply.groups()))
            self._refresh_motion_controls()
        if s.startswith("ERR:") and self._distance_pending:
            self.stop_motion()
            self._distance_status = "定距请求被拒绝：" + s[4:]
        ack = re.fullmatch(r"([A-Za-z])=([-+]?[0-9]*\.?[0-9]+)\s+OK", s)
        if ack:
            cn = ack.group(1).upper()
            if cn in self.car_param_val:
                self.car_param_val[cn] = float(ack.group(2))
        self.record_line(s)
        # 显示：遥测行太长，截断；回显/确认正常显示
        if s.startswith("D,"):
            self._last_telemetry = time.monotonic()
            tail = s.split(",")
            try:
                if int(tail[TELEM_COLS.index("manualControlMode")+1])==5:
                    self._manual_requested=int(tail[TELEM_COLS.index("manualReq1000")+1])/1000
                    self._manual_applied=int(tail[TELEM_COLS.index("manualApplied1000")+1])/1000
                    self._manual_rate=int(tail[TELEM_COLS.index("manualAngleRate1000")+1])/1000
                    self._manual_resume=int(tail[TELEM_COLS.index("manualResume1000")+1])/1000
                    # 实际运动倾角 = 目标角 - 平衡点 O（O 来自 PAR 回显，未知时按 0 计）
                    self._car_lean=(float(tail[TELEM_COLS.index("target100")+1])/100.0
                                    -float(self.car_param_val.get("O",0.0)))
                    self._car_speed=int(tail[TELEM_COLS.index("speed1000")+1])/1000.0
            except (ValueError,IndexError):
                pass
            try:
                fields = dict(zip(TELEM_COLS, tail[1:]))
                sequence = int(fields["jogSequence"])
                if not self._distance_synced:
                    self._distance_id = ((sequence + 1) & 0xffffffff) if self._distance_cancel else sequence
                    self._distance_synced = True
                self._update_distance_state(sequence, int(fields["jogActive"]), int(fields["jogReason"]))
                self._car_position_mm = int(fields["pos100"]) / 1080.0
                # Distance mode shows the commanded endpoint, even after timeout/cancel.
                # The controller's moving reference remains separately available in CSV.
                goal_field = "jogGoal100" if self.drive_mode.currentIndex()==0 and sequence>0 else "jogTarget100"
                self._position_target_mm = int(fields[goal_field])/1080.0
                self._position_target_t.append(int(fields["ms"])/1000.0)
                self._position_target.append(self._position_target_mm)
                if sequence == self._distance_id and self._distance_delta:
                    self._distance_goal_mm = int(fields["jogGoal100"]) / 1080.0
                    self._distance_origin_mm = self._distance_goal_mm - self._distance_delta / 10.8
            except (ValueError, KeyError):
                pass
            show = ("遥测 " + tail[1] + "ms pitch=" + (tail[2] if len(tail) > 2 else "?")
                    + " P/D=" + (tail[5] if len(tail) > 5 else "?") + "/" + (tail[6] if len(tail) > 6 else "?")
                    + " direct=" + (tail[11] if len(tail) > 11 else "?")
                    + " mix/lim/final=" + (tail[13] if len(tail) > 13 else "?") + "/"
                    + (tail[14] if len(tail) > 14 else "?") + "/" + (tail[15] if len(tail) > 15 else "?")
                    + " rx=" + str(self._car_rx_bytes))
            self.log.append(show)
            self.push_plot(s)
            self._refresh_motion_controls()
        elif len(s) < 200:
            self.log.append(s)

    def apply_param_echo(self, line):
        """仅在参数旁显示车端当前值；绝不覆盖待下发输入框、滑块或param_val。"""
        body = line[len("PAR:"):]
        found = 0
        import re
        for m in re.finditer(r"(?<![A-Z])([A-Z])=([-+]?[0-9]*\.?[0-9]+)", body):
            cn, vstr = m.group(1), m.group(2)
            if cn not in self.ctrl:
                continue
            try:
                v = float(vstr)
            except ValueError:
                continue
            self.car_param_val[cn] = v
            info = self.ctrl[cn]
            info["car"].setText(f"车端: {v:.{info['dec']}f}")
            found += 1
        # 两字母 RAM-only 项（PAR 行末尾的 SP=/MS=）单独解析，单字母正则不会命中。
        for m in re.finditer(r"(?<![A-Z])(MS|SP)=([-+]?[0-9]*\.?[0-9]+)", body):
            cn, vstr = m.group(1), m.group(2)
            info = self.ctrl.get(cn)
            if info is None:
                continue
            try:
                v = float(vstr)
            except ValueError:
                continue
            self.car_param_val[cn] = v
            info["car"].setText(f"车端: {v:.{info['dec']}f}")
            found += 1
        if found:
            self.log.append(f"已显示车端当前参数 {found} 项；待下发数值保持不变")
            self.status.setText(f"已连接 · 车端回显已更新 {found} 项 · 输入值未改动")

    # ---------- 操作 ----------
    def do_connect(self):
        self.ble._wanted = True
        self.run_coro(self.ble.connect(), "连接")

    def do_ask(self):
        self.run_coro(self.ble.send("?"), "回显")

    def _update_saved_state(self, flag):
        """按车端 PAR 里的 SAVED= 更新持久化提示；旧固件没有该字段就禁用按钮。"""
        self._param_persist_supported = flag in ("0", "1")
        self._param_saved = flag == "1"
        for button in (self.btn_save, self.btn_load, self.btn_def):
            button.setEnabled(self._param_persist_supported)
        if not self._param_persist_supported:
            self.save_state.setText("参数：固件无 SAVE")
            self.save_state.setStyleSheet("color:#999;")
        elif self._param_saved:
            self.save_state.setText("参数：已存车端")
            self.save_state.setStyleSheet("color:#2e7d32;")
        else:
            self.save_state.setText("参数：未保存，点「保存到车端」")
            self.save_state.setStyleSheet("color:#ef6c00;")

    async def _persist_sequence(self, command, label):
        """整词命令 -> 等车端写完 flash -> 再问一次 ?，用 SAVED= 刷新提示。"""
        if not self._require_pid_profile():
            return
        if not await self.ble.send(command):
            self.status.setText(f"{label}下发失败")
            return
        # 写 flash 时固件会停住取指（单条约 0.5ms，换扇区擦除可到 1s），等它写完再问
        await asyncio.sleep(0.30)
        await self.ble.send("?")

    def do_save(self):
        self.status.setText("正在把参数写进车端 flash…")
        self.run_coro(self._persist_sequence("SAVE", "保存"), "保存到车端")

    def do_load(self):
        self.status.setText("正在用 flash 里的一组覆盖车端参数…")
        self.run_coro(self._persist_sequence("LOAD", "读回"), "从车端读回")

    def do_def(self):
        self.status.setText("正在恢复车端编译默认值（不覆盖已存记录）…")
        self.run_coro(self._persist_sequence("DEF", "恢复默认"), "恢复出厂值")

    def _preview_val(self, cn, v):
        return v / self.ctrl[cn]["scale"]

    def preview(self, cn, v):
        info = self.ctrl[cn]
        info["box"].setText(f"{self._preview_val(cn, v):.{info['dec']}f}")

    def commit_box(self, cn):
        info = self.ctrl[cn]
        try:
            v = float(info["box"].text())
        except ValueError:
            info["cmt"].setText("无效"); return
        v = max(info["lo"], min(info["hi"], v))
        info["sl"].blockSignals(True)
        info["sl"].setValue(int(round(v * info["scale"])))
        info["sl"].blockSignals(False)
        info["box"].setText(f"{v:.{info['dec']}f}")
        self.send_code(cn)

    def commit_slider(self, cn):
        info = self.ctrl[cn]
        v = self._preview_val(cn, info["sl"].value())
        info["box"].setText(f"{v:.{info['dec']}f}")
        self.send_code(cn)

    def send_code(self, cn):
        if not self._require_pid_profile():
            return
        info = self.ctrl[cn]
        v = float(info["box"].text())
        self.param_val[cn] = v
        cmd = f"{cn} {v:.{info['dec']}f}"
        info["cmt"].setText(f"发 {cmd}")
        self.run_coro(self.ble.send(cmd), cmd)

    def send_all(self):
        if not self._require_pid_profile():
            return
        commands = []
        for cn, *_ in PARAMS:
            info = self.ctrl[cn]
            try:
                value = float(info["box"].text())
            except ValueError:
                info["cmt"].setText("无效，全部下发已取消")
                self.status.setText(f"{cn} 不是有效数字，未下发")
                return
            value = max(info["lo"], min(info["hi"], value))
            info["sl"].blockSignals(True)
            info["sl"].setValue(int(round(value * info["scale"])))
            info["sl"].blockSignals(False)
            value = self._preview_val(cn, info["sl"].value())
            info["box"].setText(f"{value:.{info['dec']}f}")
            self.param_val[cn] = value
            command = f"{cn} {value:.{info['dec']}f}"
            info["cmt"].setText(f"待发 {command}")
            commands.append((cn, command))

        async def send_sequence():
            # 单协程顺序写入，避免旧实现多线程并发造成BLE命令乱序或丢失。
            for cn, command in commands:
                ok = await self.ble.send(command)
                if not ok:
                    raise RuntimeError(f"{cn} 下发失败")
                await asyncio.sleep(0.10)
            await self.ble.send("?")
            self.bridge.msg.emit("全部参数已顺序下发并请求回显 ✓")

        self.status.setText(f"正在顺序下发 {len(commands)} 项…")
        self.run_coro(send_sequence(), "顺序下发全部")

    # ---------- hybrid 预设 ----------
    def apply_preset(self, preset_name):
        """预设按钮：把值写进输入框/滑块，再按顺序发已有文本命令，最后发 ? 回读。"""
        if not self._require_pid_profile():
            return
        items = dict(PRESETS).get(preset_name)
        if not items:
            return
        commands = []
        for cmd, value in items:
            info = self.ctrl.get(cmd)
            if info is None:
                continue
            value = float(value)
            value = max(info["lo"], min(info["hi"], value))
            info["box"].setText(f"{value:.{info['dec']}f}")
            info["sl"].blockSignals(True)
            info["sl"].setValue(int(round(value * info["scale"])))
            info["sl"].blockSignals(False)
            self.param_val[cmd] = value
            command = f"{cmd} {value:.{info['dec']}f}"
            info["cmt"].setText(f"预设待发 {command}")
            commands.append((cmd, command))
        if not commands:
            return
        text = " · ".join(c for _, c in commands)
        self.status.setText(f"预设「{preset_name}」下发中：{text}")
        self.log.append(f"预设「{preset_name}」：{text} → ? 回读")

        async def send_sequence():
            for cmd, command in commands:
                if not await self.ble.send(command):
                    self.bridge.msg.emit(f"预设「{preset_name}」下发失败：{command}")
                    return
                await asyncio.sleep(0.10)
            await self.ble.send("?")
            self.bridge.msg.emit(
                f"预设「{preset_name}」已顺序下发 {len(commands)} 项并请求回读 ? ✓")

        self.run_coro(send_sequence(), f"预设 {preset_name}")

    def _update_scheme_label(self, scheme_tag):
        """方案标识：固件 PAR 带 SCHEME=n 时按真实方案显示；不带则保留静态 hybrid 标签。
        只读回显、不改协议（面板→车仍然只发文本命令）。"""
        names = {
            "0": ("cascade 基线（scheme 0）", "color:#00695c; font-weight:bold;"),
            "1": ("WSC 角度环 + 编码器速度/位置环（hybrid）", "color:#6a1b9a; font-weight:bold;"),
            "2": ("LQR（scheme 2）", "color:#00695c; font-weight:bold;"),
        }
        if scheme_tag not in names:
            return
        name, style = names[scheme_tag]
        text = f"控制方案：{name}（固件回显 SCHEME={scheme_tag}）"
        if scheme_tag == "1":
            text += " — P/D→角度环，K/I/N/X/Y/M/J/E/W/F/G→cascade 均生效"
        self.scheme_label.setText(text)
        self.scheme_label.setStyleSheet(style)

    def _require_pid_profile(self):
        if getattr(self, "_pid_compatible", False):
            return True
        self.status.setText("等待 PID_STEP / PROFILE=9 回显；当前固件参数单位不匹配，未下发")
        return False

    # ---------- O 快速调整 ----------
    def _sync_o_quick(self, *_a):
        """参数行 O 的任何变化（手输/滑块/批量/快速按钮）都同步到只读标签。"""
        try:
            v = float(self.ctrl["O"]["box"].text())
        except (KeyError, ValueError):
            self.o_quick_label.setText("当前 O：--")
            return
        self.o_quick_label.setText(f"待调 O：{v:.2f}°")

    def o_quick_delta(self, delta):
        try:
            base = float(self.ctrl["O"]["box"].text())
        except (KeyError, ValueError):
            base = self.o_quick_spin.value()
        self.o_quick_apply(base + delta)

    def o_quick_apply(self, target):
        """应用平衡点之前先撤销运动。"""
        self.stop_motion()
        info = self.ctrl["O"]
        if target is None:
            target = self.o_quick_spin.value()
        try:
            target = float(target)
        except (TypeError, ValueError):
            return
        target = max(info["lo"], min(info["hi"], target))
        target = float(f"{target:.{info['dec']}f}")
        info["box"].setText(f"{target:.{info['dec']}f}")
        info["sl"].blockSignals(True)
        info["sl"].setValue(int(round(target * info["scale"])))
        info["sl"].blockSignals(False)
        if hasattr(self, "param_val"):
            self.param_val["O"] = target
        info["cmt"].setText(f"发 O {target:.2f}")
        self.o_quick_spin.setValue(target)
        self.status.setText(f"O 快速调整 → {target:.2f}°（先发 ^ 0,0 再发 O）")
        self.run_coro(self._o_quick_sequence(target), f"O {target:.2f}")

    async def _o_quick_sequence(self, target):
        await self.ble.send("SP 0")
        # 兼容旧手动控制的归零门控。
        if not await self.ble.send("^ 0,0"):
            self.status.setText("O 调整失败：^ 0,0 未送达")
            return
        await asyncio.sleep(0.5)
        if await self.ble.send(f"O {target:.2f}"):
            self.status.setText(f"O = {target:.2f}° 已下发（^ 0,0 → O）")
        else:
            self.status.setText("O 下发失败")

    def capture_position(self):
        """让固件把当前编码器位置设为新的回位目标。"""
        self._distance_delta = 0.0
        self._distance_origin_mm = self._distance_goal_mm = None
        self.run_coro(self.ble.send("C 1"), "设置当前位置为回位点")
        self.status.setText("已请求把当前位置设为回位点")

    def apply_pasted_params(self):
        """解析批量粘贴文本并更新待下发输入框；不自动向车辆发送。"""
        text = self.batch_input.toPlainText().strip()
        if not text:
            self.status.setText("批量参数为空")
            return

        # 支持 P=850、P:850、P 850；分隔符可为换行、空格、逗号或分号。
        pattern = re.compile(
            r"(?i)(?<![A-Za-z0-9_])([A-Z])\s*(?:=|:|\s)\s*"
            r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"
        )
        matches = pattern.findall(text)
        valid_cmds = set(self.ctrl)
        applied = []
        ignored = []

        for raw_cmd, raw_value in matches:
            cmd = raw_cmd.upper()
            if cmd not in valid_cmds:
                ignored.append(cmd)
                continue
            info = self.ctrl[cmd]
            try:
                value = float(raw_value)
            except ValueError:
                ignored.append(cmd)
                continue
            value = max(info["lo"], min(info["hi"], value))
            info["sl"].blockSignals(True)
            info["sl"].setValue(int(round(value * info["scale"])))
            info["sl"].blockSignals(False)
            # 以滑块实际可表达的精度回写，避免显示值与随后发送值不一致。
            value = self._preview_val(cmd, info["sl"].value())
            info["box"].setText(f"{value:.{info['dec']}f}")
            info["cmt"].setText("已从粘贴文本载入，未发送")
            self.param_val[cmd] = value
            applied.append(cmd)

        if not matches:
            self.status.setText("未识别参数；请使用 P=850 或 P 850 格式")
            self.log.append("批量解析失败：未找到“字母=数字”或“字母 数字”")
            return

        if applied:
            summary = ", ".join(applied)
            self.status.setText(f"已载入 {len(applied)} 项，尚未发送 · 请确认后点“下发全部”")
            self.log.append(f"批量载入（未发送）：{summary}")
        if ignored:
            self.log.append("忽略未知参数：" + ", ".join(ignored))

    # ---------- asyncio 桥 ----------
    def run_coro(self, coro, label):
        def runner():
            try:
                fut = asyncio.run_coroutine_threadsafe(coro, self.ble.loop)
                fut.result(timeout=20)
            except Exception as e:
                self.bridge.msg.emit(f"{label}:{str(e)[:40]}")
        threading.Thread(target=runner, daemon=True).start()

    def start_turn(self, direction):
        if not (self.turn_enable.isChecked() and self._turn_supported
                and time.monotonic()-self._last_telemetry < 1.5):
            self.turn_label.setText("需启用转向并保持实时遥测")
            return
        if self._distance_pending or self._distance_active: self.stop_motion()
        if self.turn_reverse.isChecked(): direction = -direction
        self._turn_value = direction*self.turn_strength.value()
        self.turn_label.setText(f"请求差速 {self._turn_value:+d} Hz；松手回零")
        self.turn_tick()

    def _forward_ready(self):
        return (self._distance_supported and self._distance_synced and (self.drive_mode.currentIndex()==1 or self.car_param_val.get("X", 0) > .0001)
                and bool(self.ble.client and self.ble.client.is_connected)
                and time.monotonic()-self._last_telemetry < 1.5)

    def _remote_toggle(self, checked):
        if not checked:
            self.stop_motion()
        self._refresh_motion_controls()

    def _refresh_motion_controls(self):
        moving = self._distance_pending or self._distance_active or self._distance_cancel
        ready = self._forward_ready() and self.turn_enable.isChecked()
        self.forward_button.setEnabled(ready and not moving)
        self.backward_button.setEnabled(ready and not moving)
        self.forward_strength.setEnabled(self._distance_supported and not moving and self.drive_mode.currentIndex()==0)
        self.drive_mode.setEnabled(self._distance_supported and not moving and not self._forward_value)
        self.travel_speed.setEnabled(self._distance_supported and not moving and not self._forward_value)
        turn_ready = (self._turn_supported and self.turn_enable.isChecked()
                      and bool(self.ble.client and self.ble.client.is_connected)
                      and time.monotonic()-self._last_telemetry < 1.5)
        self.turn_left.setEnabled(turn_ready)
        self.turn_right.setEnabled(turn_ready)
        if not self._distance_supported:
            text = "等待平滑速度固件回显（SPEEDRAMP=1，最大1000mm）"
        elif not self._forward_ready():
            text = "需实时遥测；定距模式还需位置环开启（X>0）"
        else:
            text = self._distance_status
            if self._distance_origin_mm is not None and self._distance_delta:
                direction = 1 if self._distance_delta > 0 else -1
                moved = direction * (self._car_position_mm - self._distance_origin_mm)
                text += f" · 已走 {moved:.1f} / {abs(self._distance_delta)/10.8:.1f} mm"
                if self._distance_goal_mm is not None:
                    text += f" · 终点 {self._distance_goal_mm:.1f}mm"
            text += f" · 速度量程{self.travel_speed.value():g}mm/s · 请求缓变 · 速度PI调倾角 · 位置保持开启 · 倾角偏置 {self._car_lean:+.2f}°"
        self.jog_apply_status.setText(text)
        self.jog_apply_status.setStyleSheet("color:#1565c0;" if ready else "color:#616161;")

    def start_distance(self, direction):
        if not (self.turn_enable.isChecked() and self._forward_ready()):
            return
        if self._distance_pending or self._distance_active or self._distance_cancel:
            return
        if self.forward_reverse.isChecked():
            direction = -direction
        self._speed_limit_sent = None
        self._distance_id = (self._distance_id + 1) & 0xffffffff
        self._distance_delta = -direction * self.forward_strength.value() * 10.8
        self._distance_pending = True
        self._distance_sent_at = time.monotonic()
        self._distance_origin_mm = self._distance_goal_mm = None
        self._distance_status = "等待车端接受定距请求"
        self._forward_value = self._turn_value = 0
        self.turn_label.setText("执行后保持终点；停止、失焦或切换页签可取消")
        self.turn_tick(force=True)

    def _update_distance_state(self, sequence, active, reason):
        if sequence != self._distance_id:
            if not (self._distance_pending or self._distance_active or self._distance_cancel):
                self._distance_id = sequence
            return
        if active:
            if not self._distance_cancel:
                self._distance_pending = False
                self._distance_active = True
                self._distance_status = ("已超时，继续纠偏到原终点" if reason==7 and self._fixed_goal_supported
                                         else "定距移动中")
        elif self._distance_pending or self._distance_active or self._distance_cancel:
            self._distance_pending = self._distance_active = self._distance_cancel = False
            self._distance_status = {2:"平均位置已到位，保持终点", 3:"已停止，在当前位置驻车",
                4:"通信超时，定距已取消",5:"编码器来源变化，定距已取消",
                6:"姿态或控制条件异常，定距已取消",
                7:("定距超时，位置环继续纠偏到原终点" if self._fixed_goal_supported
                   else "定距超时，当前固件改为当前位置驻车")}.get(reason,"定距已结束")

    def distance_command(self):
        if self._distance_cancel:
            return f"~ {self._distance_id},0"
        if self._distance_pending:
            return f"~ {self._distance_id},{self._distance_delta:.3f}"
        if self._distance_active:
            return f"& {self._distance_id}"
        return None

    def on_drive_mode(self, _index):
        self.stop_motion()
        velocity = self.drive_mode.currentIndex()==1
        self.forward_button.setText("按住前进" if velocity else "前进指定距离")
        self.backward_button.setText("按住后退" if velocity else "后退指定距离")
        if _MPL_OK and hasattr(self,"plot_mode"):
            self.on_plot_mode(self.plot_mode.currentIndex())
        self._refresh_motion_controls()

    def start_forward(self, direction):
        if self.drive_mode.currentIndex()==0:
            self.start_distance(direction)
            return
        if not (self.turn_enable.isChecked() and self._forward_ready()):
            return
        if self._distance_pending or self._distance_active or self._distance_cancel:
            return
        if self.forward_reverse.isChecked(): direction=-direction
        self._speed_limit_sent=None
        self._forward_value=direction*self.travel_speed.value()*.54
        self.turn_tick(force=True)

    def stop_forward(self):
        self.stop_motion()

    def stop_motion(self):
        if self._distance_pending or self._distance_active:
            self._distance_id = (self._distance_id + 1) & 0xffffffff
            self._distance_pending = self._distance_active = False
            self._distance_cancel = True
            self._distance_status = "正在取消定距"
        self._forward_value = 0
        self.stop_turn()
        self.turn_label.setText("已撤销运动请求，平衡控制继续")

    def motion_command(self):
        return f"SP {-self._forward_value:.3f}"

    def stop_turn(self):
        self._turn_zero_pending = True
        self._turn_value = 0
        self.turn_tick(force=True)

    async def _send_motion(self):
        # Send the selected range before a new nonzero request, never ahead of a stop.
        if self._distance_pending or self._forward_value:
            limit=self.travel_speed.value()*.54
            if self._speed_limit_sent!=limit:
                if not await self.ble.send(f"MS {limit:.3f}"): return
                self._speed_limit_sent=limit
        if self.distance_command():
            await self.ble.send(self.distance_command)
        elif self._move_supported:
            await self.ble.send(self.motion_command)
        if self._turn_supported:
            await self.ble.send(lambda: f"V {self._turn_value:g}")

    def turn_tick(self, force=False):
        connected = bool(self.ble.client and self.ble.client.is_connected)
        if not connected or time.monotonic()-self._last_telemetry >= 1.5:
            if self._distance_pending or self._distance_active:
                self._distance_id = (self._distance_id + 1) & 0xffffffff
                self._distance_pending = self._distance_active = False
                self._distance_cancel = True
                self._distance_status = "遥测中断，取消定距"
                self._turn_zero_pending = True
            self._turn_value = self._forward_value = 0
            self.turn_enable.setChecked(False)
        if self._distance_pending and time.monotonic()-self._distance_sent_at > 2.0:
            self.stop_motion()
            self._distance_status = "车端未确认定距请求，已取消"
        self._refresh_motion_controls()
        if not connected or not self.ble.loop or not (self._turn_supported or self._move_supported):
            return
        if self._turn_future and not self._turn_future.done():
            return
        moving = self._distance_pending or self._distance_active or self._distance_cancel
        if not moving and not self._turn_value and not self._forward_value and not force and not self._turn_zero_pending:
            return
        self._turn_zero_pending = False
        self._turn_future = asyncio.run_coroutine_threadsafe(self._send_motion(), self.ble.loop)

    def eventFilter(self, obj, event):
        if event.type() == QEvent.ApplicationDeactivate:
            self.stop_motion()
            self.turn_enable.setChecked(False)
        return super().eventFilter(obj, event)

    def open_twin(self):
        if not self._twin.url:
            self.twin_status.setText("实时模型未配置：twin.local.json")
            return
        import webbrowser
        webbrowser.open(self._twin.url)

    def closeEvent(self, _e):
        self.stop_motion()
        self._turn_timer.stop()
        self._twin_timer.stop()
        self._twin.close()
        self.close_csv()
        super().closeEvent(_e)


def main():
    app = QApplication(sys.argv)
    w = TunePanel()
    w.show()
    try:
        sys.exit(app.exec_())
    except SystemExit:
        pass


if __name__ == "__main__":
    main()

















