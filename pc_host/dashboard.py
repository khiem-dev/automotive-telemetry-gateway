"""Automotive Telemetry & DTC Diagnostic Console GUI (F07 / F08 / T3.4).

Features:
- Non-blocking SerialWorker thread reading 32-byte binary frames at up to 50 Hz
- Smooth 10 Hz Matplotlib live plot (RPM & Coolant Temperature)
- Active OBD-II DTC dashboard (P0118, P0219, C0035, U0100) + MIL lamp indicator
- Full-Duplex controls: Clear All DTC, Set Sample Rate (10/20/50 Hz), Fault Injection
- SQLite3 persistence (host_db.sqlite) with one-click CSV export
- Built-in Simulation Mode (--simulate) for offline demos without hardware
"""

from __future__ import annotations

import argparse
import math
import queue
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from db_logger import TelemetryDB
from protocol import (
    AutoFrame,
    DTC_BIT_C0035,
    DTC_BIT_P0118,
    DTC_BIT_P0219,
    DTC_BIT_U0100,
    DTC_DESCRIPTIONS,
    DTC_NAMES,
    FAULT_INJECT_CRC_FLIP,
    FAULT_INJECT_OVER_TEMP,
    FAULT_INJECT_SHOCK,
    FRAME_SIZE,
    FrameStreamParser,
    MSG_CMD_CLEAR,
    MSG_CMD_INJECT,
    MSG_CMD_SETRATE,
    MSG_DTC_EVENT,
    MSG_TELEMETRY,
    VALID_SAMPLE_RATES,
    build_cmd_clear,
    build_cmd_inject,
    build_cmd_set_rate,
    get_default_serial_port,
)

try:
    import serial
    import serial.tools.list_ports as list_ports
except ImportError:
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]


BG_DARK = "#0F172A"
BG_CARD = "#1E293B"
BG_INPUT = "#334155"
FG_TEXT = "#F8FAFC"
FG_MUTED = "#94A3B8"
ACCENT_BLUE = "#38BDF8"
ACCENT_GREEN = "#22C55E"
ACCENT_AMBER = "#F59E0B"
ACCENT_RED = "#EF4444"


DEFAULT_EXPORTS_DIR = Path(__file__).resolve().parent.parent / "exports"


def discover_serial_ports() -> list[str]:
    ports: list[str] = []
    if list_ports is not None:
        ports = [p.device for p in list_ports.comports()]
    default = get_default_serial_port()
    if default not in ports:
        ports.insert(0, default)
    return ports


class SerialWorker(threading.Thread):
    """Background worker handling live UART or simulated 50 Hz frame stream."""

    def __init__(
        self,
        port: str,
        baud: int,
        simulate: bool,
        frame_queue: queue.Queue[AutoFrame],
        cmd_queue: queue.Queue[AutoFrame],
        status_queue: queue.Queue[str],
        db: TelemetryDB,
    ) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.simulate = simulate
        self.frame_queue = frame_queue
        self.cmd_queue = cmd_queue
        self.status_queue = status_queue
        self.db = db
        self.parser = FrameStreamParser()
        self._stop_event = threading.Event()
        self.start_time: float | None = None

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        if self.simulate:
            self._run_simulation()
        else:
            self._run_serial()

    def _emit_frame(self, frame: AutoFrame) -> None:
        if self.start_time is None:
            self.start_time = time.monotonic()
        if frame.msg_type == MSG_TELEMETRY:
            self.db.log_telemetry(frame)
        self.db.update_dtc_bitmask(frame.dtc_bitmask)
        try:
            self.frame_queue.put_nowait(frame)
        except queue.Full:
            try:
                self.frame_queue.get_nowait()
                self.frame_queue.put_nowait(frame)
            except queue.Empty:
                pass

    def _run_simulation(self) -> None:
        self.status_queue.put("CONNECTED (SIMULATION)")
        seq = 0
        rate_hz = 50
        dtc_mask = 0
        gw_crc_err = 0
        temp_fault_until = 0.0
        temp_over_since: float | None = None
        t0 = time.monotonic()

        while not self._stop_event.is_set():
            # Drain outgoing commands in simulation mode
            while True:
                try:
                    cmd = self.cmd_queue.get_nowait()
                except queue.Empty:
                    break
                if cmd.msg_type == MSG_CMD_CLEAR:
                    dtc_mask = 0
                    temp_fault_until = 0.0
                    temp_over_since = None
                    ack = AutoFrame(
                        msg_type=MSG_DTC_EVENT,
                        seq_num=cmd.seq_num,
                        timestamp_ms=int((time.monotonic() - t0) * 1000),
                        dtc_bitmask=0,
                        sample_rate=rate_hz,
                        reserved=gw_crc_err.to_bytes(2, "little") + b"\x00" * 6,
                    )
                    self._emit_frame(ack)
                elif cmd.msg_type == MSG_CMD_SETRATE and cmd.sample_rate in VALID_SAMPLE_RATES:
                    rate_hz = cmd.sample_rate
                elif cmd.msg_type == MSG_CMD_INJECT:
                    mode = cmd.reserved[0]
                    param = cmd.reserved[1] or 1
                    if mode == FAULT_INJECT_CRC_FLIP:
                        gw_crc_err = (gw_crc_err + param) & 0xFFFF
                    elif mode == FAULT_INJECT_OVER_TEMP:
                        temp_fault_until = time.monotonic() + param
                    elif mode == FAULT_INJECT_SHOCK:
                        dtc_mask |= DTC_BIT_C0035

            now = time.monotonic()
            elapsed = now - t0
            rpm = int(2800 + 1800 * math.sin(elapsed * 0.7))
            temp_c = 125.0 if now < temp_fault_until else (88.0 + 7.0 * math.sin(elapsed * 0.3))
            if temp_c > 105.0:
                if temp_over_since is None:
                    temp_over_since = now
                elif (now - temp_over_since) >= 2.0:
                    dtc_mask |= DTC_BIT_P0118
            else:
                temp_over_since = None

            ax = int(80 * math.sin(elapsed * 2.1))
            ay = int(60 * math.cos(elapsed * 1.7))
            az = 1000 + int(30 * math.sin(elapsed * 3.0))

            frame = AutoFrame(
                msg_type=MSG_TELEMETRY,
                seq_num=seq & 0xFFFF,
                timestamp_ms=int(elapsed * 1000),
                rpm=rpm,
                coolant_c_x10=int(temp_c * 10),
                accel_x_mg=ax,
                accel_y_mg=ay,
                accel_z_mg=az,
                dtc_bitmask=dtc_mask,
                sample_rate=rate_hz,
                reserved=gw_crc_err.to_bytes(2, "little") + b"\x00" * 6,
            )
            seq += 1
            for decoded in self.parser.feed(frame.pack()):
                self._emit_frame(decoded)

            time.sleep(1.0 / rate_hz)

        self.db.flush()
        self.status_queue.put("DISCONNECTED")

    def _run_serial(self) -> None:
        if serial is None:
            self.status_queue.put("ERROR: pyserial not installed")
            return

        try:
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.timeout = 0.05
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
        except Exception as exc:
            self.status_queue.put(f"ERROR: {exc}")
            return

        time.sleep(1.5)
        ser.reset_input_buffer()
        self.status_queue.put(f"CONNECTED ({self.port})")

        try:
            while not self._stop_event.is_set():
                # Send any pending Full-Duplex commands to ESP2
                while True:
                    try:
                        cmd = self.cmd_queue.get_nowait()
                    except queue.Empty:
                        break
                    ser.write(cmd.pack())
                    ser.flush()

                waiting = ser.in_waiting
                chunk = ser.read(max(waiting, FRAME_SIZE))
                if not chunk:
                    continue

                for frame in self.parser.feed(chunk):
                    self._emit_frame(frame)
        except Exception as exc:
            self.status_queue.put(f"ERROR: {exc}")
        finally:
            ser.close()
            self.db.flush()
            if self._stop_event.is_set():
                self.status_queue.put("DISCONNECTED")


class AutomotiveDashboard(tk.Tk):
    """Main Tkinter + Matplotlib Automotive Diagnostic Dashboard."""

    def __init__(self, initial_port: str, baud: int, db_path: str, simulate: bool) -> None:
        super().__init__()
        self.title("Automotive Telemetry & DTC Diagnostic Console")
        self.geometry("1220x780")
        self.minsize(1040, 680)
        self.configure(bg=BG_DARK)

        self.baud = baud
        self.db = TelemetryDB(db_path)
        self.worker: SerialWorker | None = None
        self.frame_queue: queue.Queue[AutoFrame] = queue.Queue(maxsize=256)
        self.cmd_queue: queue.Queue[AutoFrame] = queue.Queue(maxsize=32)
        self.status_queue: queue.Queue[str] = queue.Queue(maxsize=16)
        self.cmd_seq = 0
        self.last_clear_tx_time: float | None = None
        self.last_clear_latency_ms: float | None = None

        # Sliding plot buffers (10 seconds @ 50 Hz = 500 points)
        self.plot_t: deque[float] = deque(maxlen=400)
        self.plot_rpm: deque[int] = deque(maxlen=400)
        self.plot_temp: deque[float] = deque(maxlen=400)
        self.plot_t0 = time.monotonic()

        self.port_var = tk.StringVar(value=initial_port)
        self.sim_var = tk.BooleanVar(value=simulate)
        self.rate_var = tk.IntVar(value=50)
        self.status_var = tk.StringVar(value="DISCONNECTED")

        self._setup_styles()
        self._build_ui()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(100, self._poll_updates)
        if simulate:
            self.after(200, self._toggle_connect)

    def _setup_styles(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("Dark.TFrame", background=BG_DARK)
        style.configure("Card.TFrame", background=BG_CARD)
        style.configure("Card.TLabelframe", background=BG_CARD, foreground=ACCENT_BLUE, borderwidth=1)
        style.configure("Card.TLabelframe.Label", background=BG_CARD, foreground=ACCENT_BLUE, font=("Helvetica", 11, "bold"))
        style.configure("Title.TLabel", background=BG_DARK, foreground=FG_TEXT, font=("Helvetica", 14, "bold"))
        style.configure("Card.TLabel", background=BG_CARD, foreground=FG_TEXT, font=("Helvetica", 11))
        style.configure("Muted.TLabel", background=BG_CARD, foreground=FG_MUTED, font=("Helvetica", 10))
        style.configure("Metric.TLabel", background=BG_CARD, foreground=ACCENT_BLUE, font=("Menlo", 22, "bold"))
        style.configure("TRadiobutton", background=BG_CARD, foreground=FG_TEXT, font=("Helvetica", 10))
        style.configure("TCheckbutton", background=BG_DARK, foreground=FG_TEXT, font=("Helvetica", 10))

    def _build_ui(self) -> None:
        # ---- Top Toolbar ----
        top = ttk.Frame(self, style="Dark.TFrame", padding=(12, 10))
        top.pack(fill=tk.X)

        ttk.Label(top, text="AUTOMOTIVE TELEMETRY & DTC CONSOLE", style="Title.TLabel").pack(side=tk.LEFT)

        ctrl = ttk.Frame(top, style="Dark.TFrame")
        ctrl.pack(side=tk.RIGHT)

        ttk.Checkbutton(ctrl, text="Simulate", variable=self.sim_var).pack(side=tk.LEFT, padx=(0, 8))
        self.port_combo = ttk.Combobox(ctrl, textvariable=self.port_var, values=discover_serial_ports(), width=24)
        self.port_combo.pack(side=tk.LEFT, padx=4)

        ttk.Button(ctrl, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)
        self.connect_btn = ttk.Button(ctrl, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=6)

        self.status_badge = tk.Label(
            ctrl,
            textvariable=self.status_var,
            bg=BG_INPUT,
            fg=FG_MUTED,
            font=("Helvetica", 10, "bold"),
            padx=10,
            pady=4,
        )
        self.status_badge.pack(side=tk.LEFT, padx=(6, 0))

        # ---- Main 2x2 Grid ----
        body = ttk.Frame(self, style="Dark.TFrame", padding=(12, 0, 12, 12))
        body.pack(fill=tk.BOTH, expand=True)
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)
        body.rowconfigure(0, weight=2)
        body.rowconfigure(1, weight=3)

        # ---- Panel 1: Live Engine Telemetry (Top-Left) ----
        tel_frame = ttk.LabelFrame(body, text="  LIVE ENGINE TELEMETRY  ", style="Card.TLabelframe", padding=12)
        tel_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 8), pady=(0, 8))
        tel_frame.columnconfigure(0, weight=1)
        tel_frame.columnconfigure(1, weight=1)

        # RPM
        ttk.Label(tel_frame, text="ENGINE SPEED (RPM)", style="Muted.TLabel").grid(row=0, column=0, sticky="w")
        self.rpm_label = ttk.Label(tel_frame, text="0 RPM", style="Metric.TLabel")
        self.rpm_label.grid(row=1, column=0, sticky="w", pady=(2, 4))
        self.rpm_bar = ttk.Progressbar(tel_frame, maximum=8000, mode="determinate")
        self.rpm_bar.grid(row=2, column=0, sticky="ew", padx=(0, 14), pady=(0, 10))

        # Coolant Temp
        ttk.Label(tel_frame, text="COOLANT TEMPERATURE", style="Muted.TLabel").grid(row=0, column=1, sticky="w")
        self.temp_label = ttk.Label(tel_frame, text="0.0 °C", style="Metric.TLabel")
        self.temp_label.grid(row=1, column=1, sticky="w", pady=(2, 4))
        self.temp_bar = ttk.Progressbar(tel_frame, maximum=130, mode="determinate")
        self.temp_bar.grid(row=2, column=1, sticky="ew", pady=(0, 10))

        # Accel + MIL
        ttk.Label(tel_frame, text="MPU6050 3-AXIS ACCELERATION", style="Muted.TLabel").grid(row=3, column=0, sticky="w")
        self.accel_label = tk.Label(
            tel_frame,
            text="Ax=+0.00g  Ay=+0.00g  Az=+1.00g  (|a|=1.00g)",
            bg=BG_CARD,
            fg=FG_TEXT,
            font=("Menlo", 11),
        )
        self.accel_label.grid(row=4, column=0, sticky="w", pady=(4, 0))

        ttk.Label(tel_frame, text="MIL (CHECK ENGINE LAMP)", style="Muted.TLabel").grid(row=3, column=1, sticky="w")
        self.mil_badge = tk.Label(
            tel_frame,
            text="  MIL OFF — SYSTEM OK  ",
            bg=ACCENT_GREEN,
            fg="#052E16",
            font=("Helvetica", 11, "bold"),
            padx=10,
            pady=4,
        )
        self.mil_badge.grid(row=4, column=1, sticky="w", pady=(4, 0))

        # ---- Panel 2: Active DTCs (Top-Right) ----
        dtc_frame = ttk.LabelFrame(body, text="  ACTIVE DIAGNOSTIC TROUBLE CODES (DTC)  ", style="Card.TLabelframe", padding=12)
        dtc_frame.grid(row=0, column=1, sticky="nsew", pady=(0, 8))

        self.dtc_labels: dict[str, tk.Label] = {}
        for _, code in DTC_NAMES:
            row_f = tk.Frame(dtc_frame, bg=BG_CARD)
            row_f.pack(fill=tk.X, pady=3)
            badge = tk.Label(
                row_f,
                text=" OK ",
                bg="#14532D",
                fg=ACCENT_GREEN,
                font=("Menlo", 9, "bold"),
                width=7,
            )
            badge.pack(side=tk.LEFT, padx=(0, 8))
            desc = tk.Label(
                row_f,
                text=f"{code} — {DTC_DESCRIPTIONS[code]}",
                bg=BG_CARD,
                fg=FG_TEXT,
                font=("Helvetica", 10),
                anchor="w",
            )
            desc.pack(side=tk.LEFT, fill=tk.X, expand=True)
            self.dtc_labels[code] = badge

        btn_row = tk.Frame(dtc_frame, bg=BG_CARD)
        btn_row.pack(fill=tk.X, pady=(10, 0))
        ttk.Button(btn_row, text="Clear All DTC", command=self._send_clear_dtc).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(btn_row, text="Export CSV Logs", command=self._export_csv).pack(side=tk.LEFT)

        self.nvs_label = tk.Label(
            dtc_frame,
            text="NVS Stored History: NONE",
            bg=BG_CARD,
            fg=FG_MUTED,
            font=("Menlo", 9),
            anchor="w",
        )
        self.nvs_label.pack(fill=tk.X, pady=(6, 0))

        # ---- Panel 3: Real-Time Plot (Bottom-Left) ----
        plot_frame = ttk.LabelFrame(body, text="  REAL-TIME PLOT (RPM & COOLANT TEMP)  ", style="Card.TLabelframe", padding=6)
        plot_frame.grid(row=1, column=0, sticky="nsew", padx=(0, 8))

        self.fig = Figure(figsize=(6.4, 3.4), dpi=100, facecolor=BG_CARD)
        self.ax_rpm = self.fig.add_subplot(111)
        self.ax_rpm.set_facecolor(BG_DARK)
        self.ax_rpm.tick_params(colors=FG_MUTED, labelsize=8)
        self.ax_rpm.set_ylabel("RPM", color=ACCENT_BLUE, fontsize=9)
        self.ax_rpm.set_xlabel("Time (s)", color=FG_MUTED, fontsize=9)
        self.ax_rpm.set_ylim(0, 8200)
        self.ax_rpm.grid(True, color="#1E293B", linestyle="--", linewidth=0.6)

        self.ax_temp = self.ax_rpm.twinx()
        self.ax_temp.tick_params(colors=ACCENT_AMBER, labelsize=8)
        self.ax_temp.set_ylabel("Coolant (°C)", color=ACCENT_AMBER, fontsize=9)
        self.ax_temp.set_ylim(30, 135)
        self.ax_temp.axhline(105.0, color=ACCENT_RED, linestyle=":", linewidth=1.0, alpha=0.8)

        (self.line_rpm,) = self.ax_rpm.plot([], [], color=ACCENT_BLUE, linewidth=1.6, label="RPM")
        (self.line_temp,) = self.ax_temp.plot([], [], color=ACCENT_AMBER, linewidth=1.6, label="Temp °C")
        self.fig.tight_layout()

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # ---- Panel 4: Control, Fault Injection & Health Metrics (Bottom-Right) ----
        ctl_frame = ttk.LabelFrame(body, text="  CONTROL, FAULT INJECTION & KPI METRICS  ", style="Card.TLabelframe", padding=12)
        ctl_frame.grid(row=1, column=1, sticky="nsew")

        ttk.Label(ctl_frame, text="ECU SAMPLING RATE (FULL-DUPLEX SPI MOSI)", style="Muted.TLabel").pack(anchor="w")
        rate_row = tk.Frame(ctl_frame, bg=BG_CARD)
        rate_row.pack(fill=tk.X, pady=(4, 10))
        for r in VALID_SAMPLE_RATES:
            ttk.Radiobutton(rate_row, text=f"{r} Hz", value=r, variable=self.rate_var).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(rate_row, text="Apply Rate", command=self._send_set_rate).pack(side=tk.RIGHT)

        ttk.Label(ctl_frame, text="SOFTWARE FAULT INJECTION (TC-01 / TC-02)", style="Muted.TLabel").pack(anchor="w", pady=(4, 4))
        inj_row1 = tk.Frame(ctl_frame, bg=BG_CARD)
        inj_row1.pack(fill=tk.X, pady=2)
        ttk.Button(inj_row1, text="Inject 10x CRC Flip", command=lambda: self._send_inject(FAULT_INJECT_CRC_FLIP, 10)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(inj_row1, text="Inject 100x CRC (TC-01)", command=lambda: self._send_inject(FAULT_INJECT_CRC_FLIP, 100)).pack(side=tk.LEFT, fill=tk.X, expand=True)

        inj_row2 = tk.Frame(ctl_frame, bg=BG_CARD)
        inj_row2.pack(fill=tk.X, pady=(2, 10))
        ttk.Button(inj_row2, text="Inject Over-Temp 3s", command=lambda: self._send_inject(FAULT_INJECT_OVER_TEMP, 3)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(inj_row2, text="Inject Shock 3.0g", command=lambda: self._send_inject(FAULT_INJECT_SHOCK, 1)).pack(side=tk.LEFT, fill=tk.X, expand=True)

        ttk.Label(ctl_frame, text="LINK HEALTH & KPI METRICS", style="Muted.TLabel").pack(anchor="w", pady=(4, 4))
        self.kpi_text = tk.Label(
            ctl_frame,
            text="RX Frames: 0 | ECU Rate: -- Hz | Meas: 0.0 Hz\nPacket Loss: 0.000% (0 dropped)\nPC CRC Err: 0 | GW SPI CRC Err: 0\nLast Clear Latency: -- ms | DB Rows: 0",
            bg=BG_DARK,
            fg=FG_TEXT,
            font=("Menlo", 10),
            justify=tk.LEFT,
            anchor="w",
            padx=10,
            pady=10,
        )
        self.kpi_text.pack(fill=tk.BOTH, expand=True)

    def _refresh_ports(self) -> None:
        ports = discover_serial_ports()
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            self.worker.stop()
            self.worker.join(timeout=1.5)
            self.worker = None
            self.connect_btn.configure(text="Connect")
            return

        self.plot_t.clear()
        self.plot_rpm.clear()
        self.plot_temp.clear()
        self.plot_t0 = time.monotonic()

        self.worker = SerialWorker(
            port=self.port_var.get().strip(),
            baud=self.baud,
            simulate=self.sim_var.get(),
            frame_queue=self.frame_queue,
            cmd_queue=self.cmd_queue,
            status_queue=self.status_queue,
            db=self.db,
        )
        self.worker.start()
        self.connect_btn.configure(text="Disconnect")

    def _next_cmd_seq(self) -> int:
        self.cmd_seq = (self.cmd_seq + 1) & 0xFFFF
        return self.cmd_seq

    def _send_clear_dtc(self) -> None:
        if self.worker is None or not self.worker.is_alive():
            return
        self.last_clear_tx_time = time.monotonic()
        self.cmd_queue.put(build_cmd_clear(seq_num=self._next_cmd_seq()))

    def _send_set_rate(self) -> None:
        if self.worker is None or not self.worker.is_alive():
            return
        self.cmd_queue.put(build_cmd_set_rate(self.rate_var.get(), seq_num=self._next_cmd_seq()))

    def _send_inject(self, mode: int, param: int) -> None:
        if self.worker is None or not self.worker.is_alive():
            return
        self.cmd_queue.put(build_cmd_inject(mode, param=param, seq_num=self._next_cmd_seq()))

    def _export_csv(self) -> None:
        DEFAULT_EXPORTS_DIR.mkdir(parents=True, exist_ok=True)
        out_dir = filedialog.askdirectory(
            title="Select Folder for Telemetry & DTC CSV Export",
            initialdir=str(DEFAULT_EXPORTS_DIR),
        )
        if not out_dir:
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        tel_path = Path(out_dir) / f"telemetry_{stamp}.csv"
        dtc_path = Path(out_dir) / f"dtc_history_{stamp}.csv"
        n_tel = self.db.export_telemetry_csv(tel_path)
        n_dtc = self.db.export_dtc_csv(dtc_path)
        messagebox.showinfo(
            "CSV Export Complete",
            f"Exported {n_tel} telemetry rows -> {tel_path}\nExported {n_dtc} DTC rows -> {dtc_path}",
        )

    def _poll_updates(self) -> None:
        # Update connection status badge
        while True:
            try:
                st = self.status_queue.get_nowait()
            except queue.Empty:
                break
            self.status_var.set(st)
            if st.startswith("CONNECTED"):
                self.status_badge.configure(bg="#14532D", fg=ACCENT_GREEN)
            elif st.startswith("ERROR"):
                self.status_badge.configure(bg="#7F1D1D", fg="#FCA5A5")
                self.connect_btn.configure(text="Connect")
            else:
                self.status_badge.configure(bg=BG_INPUT, fg=FG_MUTED)

        # Drain incoming decoded frames
        latest: AutoFrame | None = None
        while True:
            try:
                frame = self.frame_queue.get_nowait()
            except queue.Empty:
                break
            latest = frame
            if frame.msg_type == MSG_DTC_EVENT and frame.dtc_bitmask == 0 and self.last_clear_tx_time is not None:
                self.last_clear_latency_ms = (time.monotonic() - self.last_clear_tx_time) * 1000.0
                self.last_clear_tx_time = None
            if frame.msg_type == MSG_TELEMETRY:
                self.plot_t.append(time.monotonic() - self.plot_t0)
                self.plot_rpm.append(frame.rpm)
                self.plot_temp.append(frame.coolant_c_x10 / 10.0)

        if latest is not None:
            self._render_frame(latest)

        self.after(100, self._poll_updates)

    def _render_frame(self, frame: AutoFrame) -> None:
        if frame.msg_type == MSG_TELEMETRY:
            temp_c = frame.coolant_c_x10 / 10.0
            self.rpm_label.configure(text=f"{frame.rpm:,} RPM")
            self.rpm_bar["value"] = min(8000, frame.rpm)

            self.temp_label.configure(
                text=f"{temp_c:5.1f} °C",
                foreground=(ACCENT_RED if temp_c > 105.0 else ACCENT_AMBER),
            )
            self.temp_bar["value"] = max(0.0, min(130.0, temp_c))

            ax = frame.accel_x_mg / 1000.0
            ay = frame.accel_y_mg / 1000.0
            az = frame.accel_z_mg / 1000.0
            mag = math.sqrt(ax * ax + ay * ay + az * az)
            self.accel_label.configure(
                text=f"Ax={ax:+5.2f}g  Ay={ay:+5.2f}g  Az={az:+5.2f}g  (|a|={mag:4.2f}g)"
            )

        # Update MIL lamp & 4 DTC badges in exact 1-to-1 sync with live faults / physical ESP2 LED
        live_mask = frame.live_dtc_bitmask
        stored_mask = frame.dtc_bitmask
        if live_mask != 0:
            self.mil_badge.configure(text="  MIL ON — FAULT ACTIVE  ", bg=ACCENT_RED, fg="#FFFFFF")
        else:
            self.mil_badge.configure(text="  MIL OFF — SYSTEM OK  ", bg=ACCENT_GREEN, fg="#052E16")

        for bit, code in DTC_NAMES:
            if live_mask & bit:
                self.dtc_labels[code].configure(text="ACTIVE", bg="#7F1D1D", fg="#FCA5A5")
            else:
                self.dtc_labels[code].configure(text="  OK  ", bg="#14532D", fg=ACCENT_GREEN)

        stored_codes = [code for bit, code in DTC_NAMES if stored_mask & bit]
        self.nvs_label.configure(
            text=f"NVS Stored History: {', '.join(stored_codes) if stored_codes else 'NONE'}"
        )

        # Update Matplotlib plot
        if len(self.plot_t) >= 2:
            t_list = list(self.plot_t)
            self.line_rpm.set_data(t_list, list(self.plot_rpm))
            self.line_temp.set_data(t_list, list(self.plot_temp))
            xmax = t_list[-1]
            xmin = max(0.0, xmax - 10.0)
            self.ax_rpm.set_xlim(xmin, max(xmin + 1.0, xmax))
            self.canvas.draw_idle()

        # Update KPI summary box
        if self.worker is not None:
            stats = self.worker.parser.stats
            elapsed = (
                max(time.monotonic() - self.worker.start_time, 1e-6)
                if self.worker.start_time is not None
                else 1.0
            )
            meas_hz = stats.rx_ok / elapsed
            lat_str = f"{self.last_clear_latency_ms:.1f} ms" if self.last_clear_latency_ms is not None else "-- ms"
            self.kpi_text.configure(
                text=(
                    f"RX Frames: {stats.rx_ok:,} | ECU Rate: {frame.sample_rate} Hz | Meas: {meas_hz:4.1f} Hz\n"
                    f"Packet Loss: {stats.loss_percent:.3f}% ({stats.dropped} dropped)\n"
                    f"PC CRC Err: {stats.crc_err} | GW SPI CRC Err: {frame.gw_crc_err}\n"
                    f"Last Clear Latency: {lat_str} | DB Rows: {self.db.total_telemetry_logged:,}"
                )
            )

    def _on_close(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            self.worker.stop()
            self.worker.join(timeout=1.5)
        self.db.close()
        self.destroy()


def main() -> int:
    ap = argparse.ArgumentParser(description="Automotive Telemetry & DTC Diagnostic Dashboard")
    ap.add_argument("--port", default=get_default_serial_port(), help="ESP2 Gateway serial port")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    ap.add_argument("--db", default=str(DEFAULT_EXPORTS_DIR / "host_db.sqlite"), help="SQLite log file path")
    ap.add_argument("--simulate", action="store_true", help="Start immediately in offline simulation mode")
    args = ap.parse_args()

    app = AutomotiveDashboard(
        initial_port=args.port,
        baud=args.baud,
        db_path=args.db,
        simulate=args.simulate,
    )
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
