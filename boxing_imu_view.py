"""BOXING 手套上位机。

连接名称以 BOXING 开头的设备，订阅 FFE4，用按钮向 FFE1 写入
C5 5C 0C 02 开启 130 字节六轴原始数据流，并实时显示。

运行：python boxing_imu_view.py
"""

from __future__ import annotations

import asyncio
import csv
import math
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import ttk

try:
    from bleak import BleakClient, BleakScanner
    from bleak.exc import BleakError
except ImportError:
    print("缺少 bleak。请先执行: pip install bleak", file=sys.stderr)
    raise SystemExit(1)

SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
WRITE_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"
NOTIFY_UUID = "0000ffe4-0000-1000-8000-00805f9b34fb"

CMD_STREAM_ON = bytes.fromhex("C55C0C02")
CMD_STREAM_OFF = bytes.fromhex("C55C0C00")

IMU_LEN = 130
IMU_HEADER = b"\xD5\x5D\x0C"
MIN_MTU = 133
SCAN_TIMEOUT = 6.0
UI_INTERVAL_MS = 33
WAVE_LEN = 420

ACCEL_TO_G = 0.000488
GYRO_TO_DPS = 0.070
OUTPUT_DIR = Path(__file__).resolve().parent / "data"
CSV_HEADER = (
    "时间", "AX", "AY", "AZ", "GX", "GY", "GZ",
    "加速度模长(g)", "角速度模长(°/s)", "Roll(°)", "Pitch(°)", "Yaw(°)",
)

AXES = (
    ("加速度 X", "g", ACCEL_TO_G, "#2563eb"),
    ("加速度 Y", "g", ACCEL_TO_G, "#059669"),
    ("加速度 Z", "g", ACCEL_TO_G, "#d97706"),
    ("角速度 X", "°/s", GYRO_TO_DPS, "#7c3aed"),
    ("角速度 Y", "°/s", GYRO_TO_DPS, "#db2777"),
    ("角速度 Z", "°/s", GYRO_TO_DPS, "#0f766e"),
)

BG = "#eef1f4"
CARD = "#ffffff"
MUTED = "#64748b"
INK = "#0f172a"


def format_bytes(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def format_converted(value: int, unit: str, scale: float) -> str:
    scaled = value * scale
    if unit == "g":
        return f"{scaled:.3f} g"
    return f"{scaled:.1f} °/s"


def magnitudes(sample: tuple[int, ...]) -> tuple[float, float]:
    """加速度模长单位 g，角速度模长单位 °/s。系数与固件 ±16 g、±2000 °/s 一致。"""
    ax, ay, az, gx, gy, gz = sample
    accel = math.hypot(ax, ay, az) * ACCEL_TO_G
    gyro = math.hypot(gx, gy, gz) * GYRO_TO_DPS
    return accel, gyro


class AttitudeState:
    """协议 5.1 的旧固件姿态解算。输出 Roll、Pitch、Yaw，单位度。"""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.q0 = 1.0
        self.q1 = 0.0
        self.q2 = 0.0
        self.q3 = 0.0
        self.ex_int = 0.0
        self.ey_int = 0.0
        self.ez_int = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def update(self, ax_raw: int, ay_raw: int, az_raw: int, gx_raw: int, gy_raw: int, gz_raw: int) -> None:
        kp = 500.0
        ki = 0.005
        half_t = 0.0015
        ax = ax_raw * 0.488
        ay = ay_raw * 0.488
        az = az_raw * 0.488
        gx = gx_raw * 0.070
        gy = gy_raw * 0.070
        gz = gz_raw * 0.070
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm == 0.0:
            return
        ax /= norm
        ay /= norm
        az /= norm

        vx = 2.0 * (self.q1 * self.q3 - self.q0 * self.q2)
        vy = 2.0 * (self.q0 * self.q1 + self.q2 * self.q3)
        vz = self.q0 * self.q0 - self.q1 * self.q1 - self.q2 * self.q2 + self.q3 * self.q3
        ex = ay * vz - az * vy
        ey = az * vx - ax * vz
        ez = ax * vy - ay * vx

        self.ex_int += ex * ki
        self.ey_int += ey * ki
        self.ez_int += ez * ki
        gx += kp * ex + self.ex_int
        gy += kp * ey + self.ey_int
        gz += kp * ez + self.ez_int

        self.q0 += (-self.q1 * gx - self.q2 * gy - self.q3 * gz) * half_t
        self.q1 += (self.q0 * gx + self.q2 * gz - self.q3 * gy) * half_t
        self.q2 += (self.q0 * gy - self.q1 * gz + self.q3 * gx) * half_t
        self.q3 += (self.q0 * gz + self.q1 * gy - self.q2 * gx) * half_t

        norm = math.sqrt(self.q0 * self.q0 + self.q1 * self.q1 + self.q2 * self.q2 + self.q3 * self.q3)
        if norm == 0.0:
            return
        self.q0 /= norm
        self.q1 /= norm
        self.q2 /= norm
        self.q3 /= norm
        pitch_arg = 2.0 * self.q2 * self.q3 + 2.0 * self.q0 * self.q1
        if pitch_arg > 1.0:
            pitch_arg = 1.0
        elif pitch_arg < -1.0:
            pitch_arg = -1.0
        self.pitch = math.asin(pitch_arg) * 57.3
        self.roll = math.atan2(
            -2.0 * self.q1 * self.q3 + 2.0 * self.q0 * self.q2,
            self.q0 * self.q0 - self.q1 * self.q1 - self.q2 * self.q2 + self.q3 * self.q3,
        ) * 57.3
        self.yaw = math.atan2(
            2.0 * (self.q1 * self.q2 - self.q0 * self.q3),
            self.q0 * self.q0 - self.q1 * self.q1 + self.q2 * self.q2 - self.q3 * self.q3,
        ) * 57.3


class SampleRecorder:
    """把每一组六轴和模长追加到 CSV。蓝牙回调只入队，写盘在单独线程。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._queue: queue.Queue | None = None
        self._thread: threading.Thread | None = None
        self.path: Path | None = None
        self.count = 0
        self.active = False
        self.note = ""

    def start(self, directory: Path) -> Path | None:
        self.stop()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
            if thread.is_alive():
                self.note = "上一段记录还在保存，请稍后再试"
                return None
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"boxing_imu_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with self._lock:
            self.path = path
            self.count = 0
            self.note = f"记录中 0 组  {path.name}"
            self._queue = queue.Queue()
            self.active = True
            self._thread = threading.Thread(target=self._loop, args=(path, self._queue), daemon=True)
            self._thread.start()
        return path

    def add(
        self,
        stamp: str,
        sample: tuple[int, ...],
        accel: float,
        gyro: float,
        angles: tuple[float, float, float],
    ) -> None:
        with self._lock:
            if not self.active or self._queue is None:
                return
            self._queue.put((stamp, sample, accel, gyro, angles))
            self.count += 1
            if self.path is not None:
                self.note = f"记录中 {self.count} 组  {self.path.name}"

    def stop(self) -> None:
        with self._lock:
            if not self.active:
                return
            self.active = False
            pending = self._queue
            if self.count:
                self.note = f"正在保存 {self.count} 组..."
        if pending is not None:
            pending.put(None)

    def join(self, timeout: float = 2.0) -> None:
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)

    def _loop(self, path: Path, pending: queue.Queue) -> None:
        saved = 0
        try:
            with path.open("w", newline="", encoding="utf-8-sig") as handle:
                writer = csv.writer(handle)
                writer.writerow(CSV_HEADER)
                last_flush = time.monotonic()
                while True:
                    item = pending.get()
                    if item is None:
                        break
                    stamp, sample, accel, gyro, angles = item
                    writer.writerow([
                        stamp, *sample, f"{accel:.6f}", f"{gyro:.3f}",
                        f"{angles[0]:.3f}", f"{angles[1]:.3f}", f"{angles[2]:.3f}",
                    ])
                    saved += 1
                    now = time.monotonic()
                    if now - last_flush >= 1.0:
                        handle.flush()
                        last_flush = now
                handle.flush()
            self.count = saved
            self.note = f"已保存 {saved} 组  {path.name}"
        except Exception as exc:
            self.active = False
            self.note = f"记录失败：{exc}"
        print(self.note, flush=True)


def parse_imu_packet(data: bytes) -> dict | None:
    """解析 130 字节新协议包。10 组六轴均为 int16 小端原始值。"""
    if len(data) != IMU_LEN or data[:3] != IMU_HEADER:
        return None
    samples = []
    offset = 10
    for _ in range(10):
        samples.append(struct.unpack_from("<6h", data, offset))
        offset += 12
    return {
        "seq": int.from_bytes(data[3:5], "little"),
        "p1": int.from_bytes(data[5:7], "little"),
        "p2": int.from_bytes(data[7:9], "little"),
        "battery": data[9],
        "samples": samples,
    }


def describe_other(raw: bytes) -> tuple[str, dict]:
    """非 IMU 大包：版本、回显、状态和击打事件。返回日志和可更新字段。"""
    if raw[:2] == b"\xC5\x5C":
        head = raw[:4]
        tail = raw[4:]
        line = f"指令回显 {format_bytes(head)}"
        if tail and any(tail):
            line += f"  后续 {format_bytes(tail[:16])}"
        return line, {}

    if raw[:3] == b"\xD5\x5D\x06" and len(raw) >= 6:
        firmware = f"V{raw[3]}.{raw[4]}.{raw[5]}"
        return f"固件版本 {firmware}", {"firmware": firmware}

    if raw[:3] == b"\xD5\x5D\x03" and len(raw) == 11:
        battery = raw[4]
        charging = "充电" if raw[6] == 0x01 else "未充电"
        total = int.from_bytes(raw[9:11], "little", signed=True)
        line = (
            f"11 字节状态 序号 {raw[3]} 计数 {raw[5]} "
            f"电量 {battery} {charging} sum {total}"
        )
        return line, {"battery": battery}

    if raw[:3] == b"\xD5\x5D\x03" and len(raw) == 14:
        return f"压力事件 {format_bytes(raw)}", {}

    if raw[:3] == b"\xD5\x5D\x0C" and len(raw) == 5 and raw[3] == 0xFF:
        return f"能力回复 {format_bytes(raw)}", {}

    if raw[:3] == b"\xD5\x5D\x0E" and len(raw) == 8:
        return f"压力峰值 {format_bytes(raw)}", {}

    shown = format_bytes(raw[:24])
    if len(raw) > 24:
        shown += " ..."
    return f"其他通知 {len(raw)} 字节 {shown}", {}


def draw_series(canvas: tk.Canvas, values: tuple[int, ...], color: str) -> None:
    canvas.delete("all")
    width = canvas.winfo_width()
    height = canvas.winfo_height()
    if width < 8 or height < 8:
        return
    canvas.create_rectangle(0, 0, width, height, outline="", fill="#f8fafc")
    if len(values) < 2:
        canvas.create_text(
            width / 2, height / 2, text="等待数据", fill="#94a3b8", font=("Microsoft YaHei UI", 9)
        )
        return

    lo = min(values)
    hi = max(values)
    if hi == lo:
        lo -= 1
        hi += 1
    span = hi - lo
    pad = span * 0.12
    lo -= pad
    hi += pad
    span = hi - lo
    if lo < 0 < hi:
        zero_y = height - 1 - (0 - lo) / span * (height - 2)
        canvas.create_line(0, zero_y, width, zero_y, fill="#e2e8f0")

    count = len(values)
    coords: list[float] = []
    usable_h = height - 2
    for index, value in enumerate(values):
        coords.append(index * (width - 1) / (count - 1))
        coords.append(height - 1 - (value - lo) / span * usable_h)
    canvas.create_line(*coords, fill=color, width=1.6)


def self_check() -> None:
    packet = bytearray(IMU_LEN)
    packet[0:10] = bytes.fromhex("D55D0C0100E803D00750")
    packet[10:22] = bytes.fromhex("000000000008E80318FC0000")
    parsed = parse_imu_packet(bytes(packet))
    if parsed is None:
        raise AssertionError("示例包应能解析")
    if parsed["seq"] != 1 or parsed["p1"] != 1000 or parsed["p2"] != 2000 or parsed["battery"] != 80:
        raise AssertionError(f"包头字段错误: {parsed}")
    sample = parsed["samples"][0]
    if sample != (0, 0, 2048, 1000, -1000, 0):
        raise AssertionError(f"六轴示例错误: {sample}")
    if abs(sample[2] * ACCEL_TO_G - 0.999424) > 1e-6:
        raise AssertionError("加速度换算错误")
    if sample[3] * GYRO_TO_DPS != 70 or sample[4] * GYRO_TO_DPS != -70:
        raise AssertionError("角速度换算错误")
    accel, gyro = magnitudes(sample)
    if abs(accel - 2048 * ACCEL_TO_G) > 1e-6:
        raise AssertionError(f"加速度模长错误: {accel}")
    expected_gyro = math.hypot(1000, -1000, 0) * GYRO_TO_DPS
    if abs(gyro - expected_gyro) > 1e-6:
        raise AssertionError(f"角速度模长错误: {gyro}")
    level = AttitudeState()
    level.update(0, 0, 2048, 0, 0, 0)
    if abs(level.roll) > 0.01 or abs(level.pitch) > 0.01 or abs(level.yaw) > 0.01:
        raise AssertionError(f"静止 Z 轴姿态应接近 0: {level.roll}, {level.pitch}, {level.yaw}")
    tilted = AttitudeState()
    for _ in range(300):
        tilted.update(2048, 0, 0, 0, 0, 0)
    if not all(math.isfinite(value) for value in (tilted.roll, tilted.pitch, tilted.yaw)):
        raise AssertionError("姿态角不是有限值")
    if abs(tilted.roll) < 20.0:
        raise AssertionError(f"X 轴加速度应把 Roll 拉开: {tilted.roll}")
    if parse_imu_packet(bytes(packet[:129])) is not None:
        raise AssertionError("短包不应当成 IMU")

    echo, _extra = describe_other(bytes.fromhex("C55C0C02") + bytes(16))
    if "C5 5C 0C 02" not in echo or "后续" in echo:
        raise AssertionError(echo)
    dirty, _extra = describe_other(bytes.fromhex("C55C0C02FFFFFFFF"))
    if "后续" not in dirty:
        raise AssertionError(dirty)
    version_line, fields = describe_other(bytes.fromhex("D55D06010208"))
    if fields.get("firmware") != "V1.2.8" or "V1.2.8" not in version_line:
        raise AssertionError((version_line, fields))


class BoxingView(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("BOXING IMU 上位机")
        self.geometry("1100x940")
        self.minsize(980, 820)
        self.configure(bg=BG)

        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.cmd_q: queue.Queue[bytes] = queue.Queue()
        self.log_q: queue.Queue[str] = queue.Queue()
        self.worker: threading.Thread | None = None
        self.scan_worker: threading.Thread | None = None

        self.status_text = "未连接"
        self.connected = False
        self.mtu: int | None = None
        self.firmware = "--"
        self.seq: int | None = None
        self.battery: int | None = None
        self.p1: int | None = None
        self.p2: int | None = None
        self.lost = 0
        self.imu_total = 0
        self.latest: tuple[int, int, int, int, int, int] | None = None
        self.latest_rows: list[tuple[int, int, int, int, int, int]] = []
        self.armed_at: float | None = None
        self._last_seq: int | None = None
        self._pkt_times: deque[float] = deque(maxlen=64)
        self._waves: tuple[deque[int], ...] = tuple(deque(maxlen=WAVE_LEN) for _ in AXES)
        self._mag_waves: tuple[deque[float], deque[float]] = (
            deque(maxlen=WAVE_LEN),
            deque(maxlen=WAVE_LEN),
        )
        self.acc_mag: float | None = None
        self.gyro_mag: float | None = None
        self.attitude = AttitudeState()
        self.angles: tuple[float, float, float] | None = None
        self.recorder = SampleRecorder()
        self._pending_devices: list[tuple[str, str, int | None]] = []
        self._device_objects: dict = {}
        self._device_token = 0

        self._devices: list[tuple[str, str, int | None]] = []
        self._shown_token = 0
        self._ui_total_seen = -1
        self._status_shown = ""
        self._stats_shown = ""
        self._stream_shown = ""
        self._button_shown: tuple | None = None
        self._shown_raw = ["--"] * 6
        self._shown_unit = ["--"] * 6
        self._shown_mag = ["--", "--"]
        self._shown_angles = ["--", "--", "--"]
        self._record_note_shown = ""

        self.prefix_var = tk.StringVar(value="BOXING")
        self._build()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(UI_INTERVAL_MS, self._refresh)
        self._log("先扫描并连接名称以 BOXING 开头的设备，再按“开启数据流”。")

    def _build(self) -> None:
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x", padx=12, pady=(12, 6))

        tk.Label(top, text="名称前缀", bg=BG, fg=INK, font=("Microsoft YaHei UI", 10)).pack(side="left")
        self.prefix_entry = ttk.Entry(top, textvariable=self.prefix_var, width=16)
        self.prefix_entry.pack(side="left", padx=(6, 10))
        self.scan_btn = ttk.Button(top, text="扫描", command=self._scan)
        self.scan_btn.pack(side="left")
        self.connect_btn = ttk.Button(top, text="连接", command=self._connect)
        self.connect_btn.pack(side="left", padx=(6, 0))
        self.disconnect_btn = ttk.Button(top, text="断开", command=self._disconnect, state="disabled")
        self.disconnect_btn.pack(side="left", padx=(6, 0))

        self.status = tk.Label(
            self, text=self.status_text, anchor="w", justify="left", bg=BG, fg="#334155",
            font=("Microsoft YaHei UI", 10), wraplength=940,
        )
        self.status.pack(fill="x", padx=12)

        list_frame = tk.Frame(self, bg=BG)
        list_frame.pack(fill="x", padx=12, pady=(6, 8))
        self.listbox = tk.Listbox(
            list_frame, height=4, exportselection=False, activestyle="none",
            font=("Consolas", 10), bg="white", fg=INK, relief="flat",
            highlightthickness=1, highlightbackground="#d6dde6",
        )
        scroll = ttk.Scrollbar(list_frame, orient="vertical", command=self.listbox.yview)
        self.listbox.configure(yscrollcommand=scroll.set)
        self.listbox.pack(side="left", fill="x", expand=True)
        scroll.pack(side="right", fill="y")
        self.listbox.bind("<Double-Button-1>", lambda _event: self._connect())

        cmd = tk.Frame(self, bg=BG)
        cmd.pack(fill="x", padx=12, pady=(0, 6))
        style = ttk.Style()
        style.configure("Start.TButton", font=("Microsoft YaHei UI", 11, "bold"), padding=(14, 7))
        style.configure("Stop.TButton", font=("Microsoft YaHei UI", 10), padding=(12, 7))
        self.start_btn = ttk.Button(
            cmd, text="开启数据流   C5 5C 0C 02", style="Start.TButton",
            command=self._start_stream, state="disabled",
        )
        self.start_btn.pack(side="left")
        self.stop_btn = ttk.Button(
            cmd, text="关闭数据流   C5 5C 0C 00", style="Stop.TButton",
            command=self._stop_stream, state="disabled",
        )
        self.stop_btn.pack(side="left", padx=(8, 8))
        self.record_btn = ttk.Button(
            cmd, text="记录", style="Stop.TButton", command=self._toggle_record, state="disabled",
        )
        self.record_btn.pack(side="left", padx=(0, 12))
        self.stream_label = tk.Label(cmd, text="未连接", bg=BG, fg=MUTED, font=("Microsoft YaHei UI", 11, "bold"))
        self.stream_label.pack(side="left")
        self.meta_label = tk.Label(cmd, text="MTU --    固件 --", bg=BG, fg=MUTED, font=("Microsoft YaHei UI", 10))
        self.meta_label.pack(side="right")

        self.stats = tk.Label(
            self, text="等待数据", anchor="w", bg=BG, fg=INK, font=("Microsoft YaHei UI", 10),
        )
        self.stats.pack(fill="x", padx=12, pady=(0, 6))

        cards = tk.Frame(self, bg=BG)
        cards.pack(fill="x", padx=8)
        for column in range(3):
            cards.columnconfigure(column, weight=1)
        self._value_labels: list[tk.Label] = []
        self._unit_labels: list[tk.Label] = []
        self._canvases: list[tk.Canvas] = []
        for index, (title, _unit, _scale, color) in enumerate(AXES):
            card = tk.Frame(cards, bg=CARD, highlightbackground="#e5e7eb", highlightthickness=1)
            card.grid(row=index // 3, column=index % 3, sticky="nsew", padx=4, pady=4)
            tk.Label(card, text=title, bg=CARD, fg=color, font=("Microsoft YaHei UI", 10, "bold")).pack(
                anchor="w", padx=10, pady=(6, 0)
            )
            value = tk.Label(card, text="--", bg=CARD, fg=INK, font=("Consolas", 26, "bold"))
            value.pack(anchor="w", padx=10)
            unit = tk.Label(card, text="--", bg=CARD, fg=MUTED, font=("Consolas", 10))
            unit.pack(anchor="w", padx=10)
            canvas = tk.Canvas(card, height=78, bg="#f8fafc", highlightthickness=0)
            canvas.pack(fill="x", padx=8, pady=(4, 8))
            self._value_labels.append(value)
            self._unit_labels.append(unit)
            self._canvases.append(canvas)

        mag_row = tk.Frame(self, bg=BG)
        mag_row.pack(fill="x", padx=8, pady=(0, 2))
        mag_row.columnconfigure(0, weight=1)
        mag_row.columnconfigure(1, weight=1)
        self._mag_labels: list[tk.Label] = []
        self._mag_canvases: list[tk.Canvas] = []
        for column, (title, color) in enumerate((("加速度模长", "#b45309"), ("角速度模长", "#0f766e"))):
            card = tk.Frame(mag_row, bg=CARD, highlightbackground="#e5e7eb", highlightthickness=1)
            card.grid(row=0, column=column, sticky="nsew", padx=4, pady=4)
            tk.Label(card, text=title, bg=CARD, fg=color, font=("Microsoft YaHei UI", 10, "bold")).pack(
                anchor="w", padx=10, pady=(6, 0)
            )
            mag_value = tk.Label(card, text="--", bg=CARD, fg=INK, font=("Consolas", 26, "bold"))
            mag_value.pack(anchor="w", padx=10)
            canvas = tk.Canvas(card, height=56, bg="#f8fafc", highlightthickness=0)
            canvas.pack(fill="x", padx=8, pady=(4, 8))
            self._mag_labels.append(mag_value)
            self._mag_canvases.append(canvas)

        angle_row = tk.Frame(self, bg=BG)
        angle_row.pack(fill="x", padx=8, pady=(0, 2))
        for column in range(3):
            angle_row.columnconfigure(column, weight=1)
        self._angle_labels: list[tk.Label] = []
        for column, (title, color) in enumerate((("Roll", "#1d4ed8"), ("Pitch", "#7c3aed"), ("Yaw", "#be185d"))):
            card = tk.Frame(angle_row, bg=CARD, highlightbackground="#e5e7eb", highlightthickness=1)
            card.grid(row=0, column=column, sticky="nsew", padx=4, pady=4)
            tk.Label(card, text=title, bg=CARD, fg=color, font=("Microsoft YaHei UI", 10, "bold")).pack(
                anchor="w", padx=10, pady=(6, 0)
            )
            angle_value = tk.Label(card, text="--", bg=CARD, fg=INK, font=("Consolas", 26, "bold"))
            angle_value.pack(anchor="w", padx=10, pady=(0, 8))
            self._angle_labels.append(angle_value)

        tk.Label(
            self,
            text="大号数字是当前包第 10 组（最新一组）。姿态角按协议 5.1 用一包内 10 组依次解算，单位度。"
            "没有磁力计，Yaw 会慢慢漂移。开启数据流时重置姿态。",
            anchor="w", justify="left", bg=BG, fg=MUTED, font=("Microsoft YaHei UI", 9), wraplength=940,
        ).pack(fill="x", padx=12, pady=(4, 6))

        bottom = tk.PanedWindow(self, orient="horizontal", sashwidth=6, bg=BG, bd=0, sashrelief="flat")
        bottom.pack(fill="both", expand=True, padx=12, pady=(0, 12))

        left = tk.Frame(bottom, bg=BG)
        tk.Label(left, text="当前包 10 组原始值", bg=BG, fg=INK, font=("Microsoft YaHei UI", 10, "bold")).pack(
            anchor="w", pady=(0, 4)
        )
        columns = ("group", "ax", "ay", "az", "gx", "gy", "gz")
        self.tree = ttk.Treeview(left, columns=columns, show="headings", height=10)
        headings = ("组", "AX", "AY", "AZ", "GX", "GY", "GZ")
        widths = (46, 72, 72, 72, 72, 72, 72)
        for column, heading, width in zip(columns, headings, widths):
            self.tree.heading(column, text=heading)
            self.tree.column(column, width=width, anchor="center", stretch=True)
        self.tree.pack(fill="both", expand=True)
        self._row_ids = []
        for index in range(10):
            self._row_ids.append(self.tree.insert("", "end", values=(index + 1, "--", "--", "--", "--", "--", "--")))

        right = tk.Frame(bottom, bg=BG)
        tk.Label(right, text="通知", bg=BG, fg=INK, font=("Microsoft YaHei UI", 10, "bold")).pack(
            anchor="w", pady=(0, 4)
        )
        self.log = tk.Text(
            right, height=10, wrap="none", state="disabled", bg="white", fg=INK,
            font=("Consolas", 9), relief="flat", highlightthickness=1, highlightbackground="#d6dde6",
        )
        log_scroll = ttk.Scrollbar(right, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=log_scroll.set)
        self.log.pack(side="left", fill="both", expand=True)
        log_scroll.pack(side="right", fill="y")

        bottom.add(left, stretch="always", minsize=520)
        bottom.add(right, stretch="always", minsize=320)

    def _log(self, text: str) -> None:
        line = f"{datetime.now().strftime('%H:%M:%S')}  {text}"
        print(line, flush=True)
        self.log_q.put(line)

    def _set_status(self, text: str) -> None:
        with self.lock:
            self.status_text = text
        print(text, flush=True)

    def _clear_queue(self) -> None:
        while True:
            try:
                self.cmd_q.get_nowait()
            except queue.Empty:
                break

    def _scan_alive(self) -> bool:
        return self.scan_worker is not None and self.scan_worker.is_alive()

    def _conn_alive(self) -> bool:
        return self.worker is not None and self.worker.is_alive()

    def _scan(self) -> None:
        if self._scan_alive() or self._conn_alive():
            return
        prefix = self.prefix_var.get().strip() or "BOXING"
        self.prefix_var.set(prefix)
        self.stop_flag.clear()
        self.scan_btn.configure(state="disabled")
        self.scan_worker = threading.Thread(target=self._scan_thread, args=(prefix,), daemon=True)
        self.scan_worker.start()

    def _scan_thread(self, prefix: str) -> None:
        try:
            asyncio.run(self._scan_async(prefix))
        except Exception as exc:
            self._set_status(f"扫描失败：{exc}")
            self._log(f"扫描失败：{exc}")

    async def _scan_async(self, prefix: str) -> None:
        self._set_status(f"正在扫描名称以 {prefix} 开头的设备...")
        found = await BleakScanner.discover(timeout=SCAN_TIMEOUT, return_adv=True)
        devices: list[tuple[str, str, int | None]] = []
        objects = {}
        prefix_fold = prefix.casefold()
        for address, (device, adv) in found.items():
            name = device.name or getattr(adv, "local_name", None) or ""
            if not name.casefold().startswith(prefix_fold):
                continue
            rssi = getattr(adv, "rssi", None)
            if rssi is None:
                rssi = getattr(device, "rssi", None)
            devices.append((name, address, rssi))
            objects[address] = device
        devices.sort(key=lambda item: item[2] if isinstance(item[2], (int, float)) else -999, reverse=True)
        with self.lock:
            self._pending_devices = devices
            self._device_objects = objects
            self._device_token += 1
        if devices:
            self._set_status(f"发现 {len(devices)} 台名称以 {prefix} 开头的设备，选择后点连接")
        else:
            self._set_status(f"未发现名称以 {prefix} 开头的设备，附近共 {len(found)} 个广播")

    def _connect(self) -> None:
        if self._scan_alive() or self._conn_alive():
            return
        selected = self.listbox.curselection()
        if not selected:
            self._set_status("请先选择一台设备")
            return
        index = selected[0]
        if index >= len(self._devices):
            return
        name, address, _rssi = self._devices[index]
        with self.lock:
            device = self._device_objects.get(address)
        self.stop_flag.clear()
        self._clear_queue()
        self.connect_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="normal")
        self.worker = threading.Thread(
            target=self._ble_thread, args=(name, address, device), daemon=True
        )
        self.worker.start()

    def _disconnect(self) -> None:
        self.stop_flag.set()
        self._set_status("正在断开...")

    def _start_stream(self) -> None:
        if not self.connected:
            return
        self.cmd_q.put(CMD_STREAM_ON)

    def _stop_stream(self) -> None:
        if not self.connected:
            return
        self.cmd_q.put(CMD_STREAM_OFF)

    def _ble_thread(self, name: str, address: str, device) -> None:
        try:
            asyncio.run(self._ble_main(name, address, device))
        except Exception as exc:
            self._set_status(f"蓝牙失败：{exc}")
            self._log(f"蓝牙失败：{exc}")
        finally:
            self.recorder.stop()
            with self.lock:
                self.connected = False
                self.armed_at = None

    async def _ble_main(self, name: str, address: str, device) -> None:
        target = device if device is not None else address
        self._set_status(f"正在连接 {name}  {address}")
        try:
            async with BleakClient(target, timeout=20.0) as client:
                if not client.is_connected:
                    self._set_status("连接失败")
                    return
                if self.stop_flag.is_set():
                    return
                if client.services.get_service(SERVICE_UUID) is None:
                    self._set_status("已连接，但没有 FFE0 服务")
                    self._log("未发现 FFE0 服务")
                    return
                await client.start_notify(NOTIFY_UUID, self._on_notify)
                await asyncio.sleep(0.4)
                if self.stop_flag.is_set():
                    await client.stop_notify(NOTIFY_UUID)
                    return
                mtu = client.mtu_size
                note = f"已连接 {name}  {address}    MTU {mtu}"
                if mtu < MIN_MTU:
                    note += f"    MTU 低于 {MIN_MTU}，130 字节包发不出来"
                self._set_status(note)
                with self.lock:
                    self.connected = True
                    self.mtu = mtu
                self._log(f"已订阅 FFE4  {name}  {address}  MTU {mtu}")
                while not self.stop_flag.is_set():
                    try:
                        command = self.cmd_q.get_nowait()
                    except queue.Empty:
                        command = None
                    if command is not None:
                        await self._write(client, command)
                    await asyncio.sleep(0.03)
                await client.stop_notify(NOTIFY_UUID)
        except BleakError as exc:
            self._set_status(f"蓝牙失败：{exc}")
            self._log(f"蓝牙失败：{exc}")
        except Exception as exc:
            self._set_status(f"连接中断：{exc}")
            self._log(f"连接中断：{exc}")
        finally:
            with self.lock:
                self.connected = False
                self.armed_at = None
            if self.stop_flag.is_set():
                self._set_status("已断开")

    async def _write(self, client: BleakClient, data: bytes) -> None:
        try:
            characteristic = client.services.get_characteristic(WRITE_UUID)
            if characteristic is None:
                self._log("未找到 FFE1")
                return
            modes: list[bool] = []
            properties = set(characteristic.properties)
            if "write" in properties:
                modes.append(True)
            if "write-without-response" in properties:
                modes.append(False)
            if not modes:
                self._log(f"FFE1 不能写入：{characteristic.properties}")
                return
            error: Exception | None = None
            for response in modes:
                try:
                    await client.write_gatt_char(characteristic, data, response=response)
                    error = None
                    break
                except Exception as exc:
                    error = exc
            if error is not None:
                self._log(f"写入失败：{error}")
                return
            self._log(f"已写入 FFE1  {format_bytes(data)}")
            if data == CMD_STREAM_ON:
                self._arm_stream()
            elif data == CMD_STREAM_OFF:
                with self.lock:
                    self.armed_at = None
        except Exception as exc:
            self._log(f"写入失败：{exc}")

    def _arm_stream(self) -> None:
        with self.lock:
            self._last_seq = None
            self.lost = 0
            self.imu_total = 0
            self.seq = None
            self.latest = None
            self.latest_rows = []
            self.p1 = None
            self.p2 = None
            self._pkt_times.clear()
            for buf in self._waves:
                buf.clear()
            for buf in self._mag_waves:
                buf.clear()
            self.acc_mag = None
            self.gyro_mag = None
            self.attitude.reset()
            self.angles = None
            self.armed_at = time.monotonic()

    def _on_notify(self, _sender, data: bytearray) -> None:
        raw = bytes(data)
        parsed = parse_imu_packet(raw)
        if parsed is not None:
            self._accept_imu(parsed)
            return
        self._accept_other(raw)

    def _accept_imu(self, parsed: dict) -> None:
        now = time.monotonic()
        samples = parsed["samples"]
        mags = [magnitudes(sample) for sample in samples]
        note = None
        first = False
        with self.lock:
            note = self._note_seq(parsed["seq"])
            self.imu_total += 1
            first = self.imu_total == 1
            self.seq = parsed["seq"]
            self.battery = parsed["battery"]
            self.p1 = parsed["p1"]
            self.p2 = parsed["p2"]
            self.latest = samples[-1]
            self.latest_rows = samples
            self.acc_mag, self.gyro_mag = mags[-1]
            angle_rows: list[tuple[float, float, float]] = []
            for sample in samples:
                self.attitude.update(*sample)
                angle_rows.append((self.attitude.roll, self.attitude.pitch, self.attitude.yaw))
            self.angles = angle_rows[-1]
            self._pkt_times.append(now)
            for sample, (accel, gyro) in zip(samples, mags):
                for axis, value in enumerate(sample):
                    self._waves[axis].append(value)
                self._mag_waves[0].append(accel)
                self._mag_waves[1].append(gyro)
        if self.recorder.active:
            stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            for sample, (accel, gyro), angles in zip(samples, mags, angle_rows):
                self.recorder.add(stamp, sample, accel, gyro, angles)
        if first:
            self._log(f"收到 IMU 数据流，序号 {parsed['seq']}")
        if note:
            self._log(note)

    def _note_seq(self, seq: int) -> str | None:
        last = self._last_seq
        self._last_seq = seq
        if last is None:
            return None
        gap = (seq - last - 1) & 0xFFFF
        if gap == 0:
            return None
        if gap > 500:
            return f"序号从 {last} 跳到 {seq}，按新会话继续"
        self.lost += gap
        return None

    def _accept_other(self, raw: bytes) -> None:
        line, fields = describe_other(raw)
        if fields:
            with self.lock:
                if "firmware" in fields:
                    self.firmware = fields["firmware"]
                if "battery" in fields:
                    self.battery = fields["battery"]
        self._log(line)

    def _apply_devices(self, devices: list[tuple[str, str, int | None]]) -> None:
        self._devices = devices
        self.listbox.delete(0, "end")
        for name, address, rssi in devices:
            rssi_text = "RSSI 未知" if rssi is None else f"{rssi} dBm"
            self.listbox.insert("end", f"{name}    {address}    {rssi_text}")
        if devices:
            self.listbox.selection_set(0)
            self.listbox.activate(0)

    def _drain_log(self) -> None:
        added = False
        while True:
            try:
                line = self.log_q.get_nowait()
            except queue.Empty:
                break
            self.log.configure(state="normal")
            self.log.insert("end", line + "\n")
            self.log.configure(state="disabled")
            added = True
        if not added:
            return
        self.log.configure(state="normal")
        line_count = int(self.log.index("end-1c").split(".")[0])
        if line_count > 300:
            self.log.delete("1.0", f"{line_count - 300}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _snapshot(self) -> dict:
        with self.lock:
            times = tuple(self._pkt_times)
            total = self.imu_total
            data = {
                "status": self.status_text,
                "connected": self.connected,
                "mtu": self.mtu,
                "firmware": self.firmware,
                "seq": self.seq,
                "battery": self.battery,
                "p1": self.p1,
                "p2": self.p2,
                "lost": self.lost,
                "total": total,
                "armed_at": self.armed_at,
            }
            if self._device_token != self._shown_token:
                data["devices"] = list(self._pending_devices)
                data["token"] = self._device_token
            else:
                data["devices"] = None
                data["token"] = None
            if total != self._ui_total_seen:
                data["copied_total"] = total
                data["latest"] = self.latest
                data["rows"] = list(self.latest_rows)
                data["waves"] = tuple(tuple(buf) for buf in self._waves)
                data["acc_mag"] = self.acc_mag
                data["gyro_mag"] = self.gyro_mag
                data["mag_waves"] = tuple(tuple(buf) for buf in self._mag_waves)
                data["angles"] = self.angles
            else:
                data["copied_total"] = None
                data["latest"] = None
                data["rows"] = None
                data["waves"] = None
                data["acc_mag"] = None
                data["gyro_mag"] = None
                data["mag_waves"] = None
                data["angles"] = None
        now = time.monotonic()
        data["pps"] = sum(1 for stamp in times if now - stamp <= 1.0)
        data["streaming"] = bool(times) and now - times[-1] <= 0.5
        return data

    def _refresh(self) -> None:
        if not self.winfo_exists():
            return
        data = self._snapshot()
        self._drain_log()

        if data["devices"] is not None:
            self._apply_devices(data["devices"])
            self._shown_token = data["token"]

        status = data["status"]
        if status != self._status_shown:
            self._status_shown = status
            self.status.configure(text=status)

        mtu = data["mtu"]
        mtu_text = "--" if mtu is None else str(mtu)
        meta = f"MTU {mtu_text}    固件 {data['firmware']}"
        meta_color = "#b91c1c" if mtu is not None and mtu < MIN_MTU else MUTED
        if meta != getattr(self, "_meta_shown", None) or meta_color != getattr(self, "_meta_color", None):
            self._meta_shown = meta
            self._meta_color = meta_color
            self.meta_label.configure(text=meta, fg=meta_color)

        if data["streaming"]:
            stream_text, stream_color = "接收中", "#166534"
        elif data["armed_at"] is not None and data["total"] > 0:
            stream_text, stream_color = "数据中断", "#b45309"
        elif data["armed_at"] is not None:
            stream_text, stream_color = "等待 130 字节包", "#b45309"
        elif data["connected"]:
            stream_text, stream_color = "已连接，未开启数据流", MUTED
        else:
            stream_text, stream_color = "未连接", MUTED
        if stream_text != self._stream_shown:
            self._stream_shown = stream_text
            self.stream_label.configure(text=stream_text, fg=stream_color)

        def shown(value, suffix: str = "") -> str:
            return "--" if value is None else f"{value}{suffix}"

        stats = (
            f"{data['pps']} 包/秒    {data['pps'] * 10} 组/秒    序号 {shown(data['seq'])}"
            f"    累计 {data['total']}    丢包 {data['lost']}"
            f"    电量 {shown(data['battery'], '%')}    压力1 {shown(data['p1'])}    压力2 {shown(data['p2'])}"
        )
        record_note = self.recorder.note
        if record_note:
            stats = f"{stats}    {record_note}"
        if stats != self._stats_shown:
            self._stats_shown = stats
            self.stats.configure(text=stats)

        if data["copied_total"] is not None:
            latest = data["latest"]
            rows = data["rows"] or []
            waves = data["waves"]
            for index, canvas in enumerate(self._canvases):
                draw_series(canvas, waves[index], AXES[index][3])
                if latest is None:
                    raw_text, unit_text = "--", "--"
                else:
                    raw_value = latest[index]
                    raw_text = str(raw_value)
                    unit_text = format_converted(raw_value, AXES[index][1], AXES[index][2])
                if raw_text != self._shown_raw[index]:
                    self._shown_raw[index] = raw_text
                    self._value_labels[index].configure(text=raw_text)
                if unit_text != self._shown_unit[index]:
                    self._shown_unit[index] = unit_text
                    self._unit_labels[index].configure(text=unit_text)
            if len(rows) == 10:
                for index, sample in enumerate(rows):
                    self.tree.item(self._row_ids[index], values=(index + 1, *sample))
            else:
                for index in range(10):
                    self.tree.item(self._row_ids[index], values=(index + 1, "--", "--", "--", "--", "--", "--"))
            mag_texts = []
            for value, digits, unit in (
                (data["acc_mag"], 3, "g"),
                (data["gyro_mag"], 1, "°/s"),
            ):
                mag_texts.append("--" if value is None else f"{value:.{digits}f} {unit}")
            mag_colors = ("#b45309", "#0f766e")
            for index, (text, canvas) in enumerate(zip(mag_texts, self._mag_canvases)):
                draw_series(canvas, data["mag_waves"][index], mag_colors[index])
                if text != self._shown_mag[index]:
                    self._shown_mag[index] = text
                    self._mag_labels[index].configure(text=text)
            angles = data["angles"]
            for index in range(3):
                angle_text = "--" if angles is None else f"{angles[index]:.1f}°"
                if angle_text != self._shown_angles[index]:
                    self._shown_angles[index] = angle_text
                    self._angle_labels[index].configure(text=angle_text)
            self._ui_total_seen = data["copied_total"]

        scan_alive = self._scan_alive()
        conn_alive = self._conn_alive()
        record_text = "停止记录" if self.recorder.active else "记录"
        button_state = (
            "disabled" if scan_alive or conn_alive else "normal",
            "disabled" if scan_alive or conn_alive or not self._devices else "normal",
            "normal" if conn_alive else "disabled",
            "normal" if data["connected"] else "disabled",
            "normal" if data["connected"] else "disabled",
            record_text,
        )
        if button_state != self._button_shown:
            self._button_shown = button_state
            self.scan_btn.configure(state=button_state[0])
            self.connect_btn.configure(state=button_state[1])
            self.disconnect_btn.configure(state=button_state[2])
            self.start_btn.configure(state=button_state[3])
            self.stop_btn.configure(state=button_state[3])
            self.record_btn.configure(state=button_state[4], text=button_state[5])
            self.prefix_entry.configure(state="disabled" if scan_alive or conn_alive else "normal")

        self.after(UI_INTERVAL_MS, self._refresh)

    def _toggle_record(self) -> None:
        if self.recorder.active:
            self.recorder.stop()
            self._log("停止记录")
            return
        if not self.connected:
            return
        path = self.recorder.start(OUTPUT_DIR)
        if path is None:
            self._log(self.recorder.note or "暂时不能开始记录")
            return
        self._log(f"开始记录 {path}")

    def _on_close(self) -> None:
        self.stop_flag.set()
        self.recorder.stop()
        self.recorder.join()
        self.destroy()


def main() -> None:
    try:
        from ctypes import windll

        windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    BoxingView().mainloop()


if __name__ == "__main__":
    if "--check" in sys.argv:
        self_check()
        print("check ok")
    else:
        main()
