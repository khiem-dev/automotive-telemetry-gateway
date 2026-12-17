"""End-to-End PySerial binary telemetry monitor & KPI verifier (T1.5 / T2.3)."""

from __future__ import annotations

import argparse
import sys
import time

import serial

from protocol import (
    AutoFrame,
    FAULT_INJECT_CRC_FLIP,
    FRAME_SIZE,
    FrameStreamParser,
    MSG_DTC_EVENT,
    MSG_TELEMETRY,
    VALID_SAMPLE_RATES,
    build_cmd_clear,
    build_cmd_inject,
    build_cmd_set_rate,
    format_dtc_bitmask,
    get_default_serial_port,
)

DEFAULT_PORT = get_default_serial_port()
DEFAULT_BAUD = 115200
PACKET_LOSS_PASS_THRESHOLD_PCT = 0.5


def format_frame_line(frame: AutoFrame, parser: FrameStreamParser, elapsed_s: float) -> str:
    rate_hz = (parser.stats.rx_ok / elapsed_s) if elapsed_s > 0 else 0.0
    return (
        f"[PC RX] #{frame.seq_num:05d} | "
        f"RPM={frame.rpm:4d} | "
        f"Temp={frame.coolant_c_x10 / 10.0:5.1f}C | "
        f"Acc=({frame.accel_x_mg:+5d},{frame.accel_y_mg:+5d},{frame.accel_z_mg:+5d})mg | "
        f"DTC={format_dtc_bitmask(frame.dtc_bitmask):5s} | "
        f"ECU={frame.sample_rate:2d}Hz ({rate_hz:4.1f}Hz) | "
        f"Loss={parser.stats.loss_percent:4.2f}% ({parser.stats.dropped}) | "
        f"CRC_ERR={parser.stats.crc_err} | GW_CRC={frame.gw_crc_err}"
    )


def print_summary(parser: FrameStreamParser, elapsed_s: float) -> None:
    avg_rate = (parser.stats.rx_ok / elapsed_s) if elapsed_s > 0 else 0.0
    passed = (
        parser.stats.rx_ok > 0
        and parser.stats.loss_percent < PACKET_LOSS_PASS_THRESHOLD_PCT
    )
    print("\n================ END-TO-END KPI SUMMARY ================")
    print(f"Duration        : {elapsed_s:.2f} s")
    print(f"Frames RX OK    : {parser.stats.rx_ok}")
    print(f"Frames Dropped  : {parser.stats.dropped}")
    print(f"Packet Loss     : {parser.stats.loss_percent:.3f}% (target < {PACKET_LOSS_PASS_THRESHOLD_PCT:.1f}%)")
    print(f"CRC Errors      : {parser.stats.crc_err}")
    print(f"Resync Bytes    : {parser.stats.resync_bytes}")
    print(f"Average Rate    : {avg_rate:.2f} Hz")
    print(f"KPI Verdict     : {'PASS' if passed else 'CHECK'}")
    print("========================================================")


def run_simulation(count: int, print_every: int) -> int:
    """Offline self-test: feeds synthetic frames + noise + 1-bit CRC corruption."""
    parser = FrameStreamParser()
    start = time.monotonic()

    print(f"=== Simulation Mode: {count} synthetic frames (with noise & 2 corrupted frames) ===")
    for seq in range(count):
        frame = AutoFrame(
            msg_type=MSG_TELEMETRY,
            seq_num=seq,
            timestamp_ms=seq * 20,
            rpm=1000 + (seq * 17) % 6000,
            coolant_c_x10=850 + (seq % 150),
            accel_x_mg=15,
            accel_y_mg=-20,
            accel_z_mg=995,
            dtc_bitmask=0,
            sample_rate=50,
        )
        raw = bytearray(frame.pack())
        if seq in (10, 25):
            raw[10] ^= 0x01  # Flip 1 bit to test CRC rejection
            chunk = b"\xDE\xAD" + bytes(raw)
        else:
            chunk = bytes(raw)

        for decoded in parser.feed(chunk):
            if (parser.stats.rx_ok % print_every) == 0:
                print(format_frame_line(decoded, parser, max(time.monotonic() - start, 1e-6)))

    print_summary(parser, max(time.monotonic() - start, 1e-6))
    return 0


def run_serial_monitor(
    port: str,
    baud: int,
    duration_s: float,
    print_every: int,
    clear_dtc: bool = False,
    set_rate: int | None = None,
    inject_crc: int = 0,
    db_path: str | None = None,
) -> int:
    """Read live 32-byte binary frames from ESP2 Gateway over UART."""
    parser = FrameStreamParser()
    db = None
    if db_path:
        from db_logger import TelemetryDB
        db = TelemetryDB(db_path)

    print(f"=== Automotive Telemetry Serial Monitor | {port} @ {baud} bps ===")
    if duration_s > 0:
        print(f"Running for {duration_s:.0f} s (press Ctrl+C to stop early)...")
    else:
        print("Streaming continuously (press Ctrl+C to stop and print KPI summary)...")

    try:
        # Disable DTR/RTS before opening so CH343P auto-reset circuit does not hold ESP32-S3 in reset/boot mode.
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.2
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.dtr = False
        ser.rts = False
    except serial.SerialException as exc:
        print(f"[ERR] Could not open {port}: {exc}", file=sys.stderr)
        if db:
            db.close()
        return 1

    # Wait briefly for ESP32-S3 USB-HWCDC boot banner to finish, then flush stale bytes.
    time.sleep(1.5)
    ser.reset_input_buffer()

    # Send requested startup commands over Full-Duplex UART TX -> ESP2 -> SPI MOSI -> ESP1
    if clear_dtc:
        ser.write(build_cmd_clear(seq_num=1).pack())
        ser.flush()
        print("[PC TX] Sent MSG_CMD_CLEAR")
        time.sleep(0.05)
    if set_rate is not None:
        ser.write(build_cmd_set_rate(set_rate, seq_num=2).pack())
        ser.flush()
        print(f"[PC TX] Sent MSG_CMD_SETRATE -> {set_rate} Hz")
        time.sleep(0.05)
    if inject_crc > 0:
        ser.write(build_cmd_inject(FAULT_INJECT_CRC_FLIP, param=inject_crc, seq_num=3).pack())
        ser.flush()
        print(f"[PC TX] Sent MSG_CMD_INJECT (CRC 1-bit flip x{inject_crc})")

    start_time: float | None = None
    open_time = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            if duration_s > 0 and (now - open_time) >= duration_s:
                break

            waiting = ser.in_waiting
            chunk = ser.read(max(waiting, FRAME_SIZE))
            if not chunk:
                continue

            frames = parser.feed(chunk)
            for frame in frames:
                if start_time is None:
                    start_time = time.monotonic()
                if db is not None:
                    if frame.msg_type == MSG_TELEMETRY:
                        db.log_telemetry(frame)
                    db.update_dtc_bitmask(frame.dtc_bitmask)
                if (
                    frame.msg_type == MSG_DTC_EVENT
                    or (parser.stats.rx_ok % print_every) == 0
                    or parser.stats.rx_ok == 1
                ):
                    elapsed = max(time.monotonic() - start_time, 1e-6)
                    print(format_frame_line(frame, parser, elapsed))
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if db is not None:
            db.close()

    total_elapsed = (time.monotonic() - start_time) if start_time is not None else (time.monotonic() - open_time)
    print_summary(parser, total_elapsed)
    return 0


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Automotive Telemetry Gateway UART Binary Monitor")
    ap.add_argument("--port", default=DEFAULT_PORT, help=f"Serial COM port (default: {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"UART baud rate (default: {DEFAULT_BAUD})")
    ap.add_argument("--duration", type=float, default=0.0, help="Run duration in seconds (0 = infinite)")
    ap.add_argument("--print-every", type=int, default=10, help="Print every N valid frames (default: 10)")
    ap.add_argument("--clear-dtc", action="store_true", help="Send MSG_CMD_CLEAR on startup")
    ap.add_argument("--set-rate", type=int, choices=VALID_SAMPLE_RATES, default=None, help="Send MSG_CMD_SETRATE (10/20/50 Hz)")
    ap.add_argument("--inject-crc", type=int, default=0, help="Inject N 1-bit CRC flips on ESP1 (1..255)")
    ap.add_argument("--db", default=None, help="Optional SQLite DB path to log frames (e.g. host_db.sqlite)")
    ap.add_argument("--simulate", action="store_true", help="Run offline simulation without a COM port")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    if args.simulate:
        return run_simulation(count=100, print_every=max(args.print_every, 1))
    return run_serial_monitor(
        port=args.port,
        baud=args.baud,
        duration_s=args.duration,
        print_every=max(args.print_every, 1),
        clear_dtc=args.clear_dtc,
        set_rate=args.set_rate,
        inject_crc=args.inject_crc,
        db_path=args.db,
    )


if __name__ == "__main__":
    raise SystemExit(main())
