"""Automated End-to-End Hardware-in-the-Loop Verification Suite (F11 / TC-01..TC-04).

Runs automated checks against live ESP1 + ESP2 hardware over UART:
- TC-01a: Baseline 50 Hz stream Packet Loss (< 0.5%) & PC CRC errors (0)
- TC-01b: 100-frame 1-bit CRC Fault Injection via MSG_CMD_INJECT -> verifies Gateway rejects 100/100
- TC-02 : Software Over-Temp (125.0 C for 3s) -> verifies 2s debounce & P0118 latch
- TC-04a: Clear All DTC -> measures Round-Trip Latency (< 100 ms target)
- TC-04b: Dynamic Sample Rate switching (50 -> 10 -> 20 -> 50 Hz) -> verifies measured Hz
"""

from __future__ import annotations

import argparse
import sys
import time

import serial

from protocol import (
    AutoFrame,
    DTC_BIT_P0118,
    FAULT_INJECT_CRC_FLIP,
    FAULT_INJECT_OVER_TEMP,
    FRAME_SIZE,
    FrameStreamParser,
    MSG_DTC_EVENT,
    MSG_TELEMETRY,
    build_cmd_clear,
    build_cmd_inject,
    build_cmd_set_rate,
    get_default_serial_port,
)


def open_gateway_serial(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.05
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.dtr = False
    ser.rts = False
    # Allow ESP32-S3 USB-HWCDC boot + MIL self-test (~1.3s on macOS open) to complete
    time.sleep(1.5)
    ser.reset_input_buffer()
    return ser


def collect_frames(ser: serial.Serial, duration_s: float) -> tuple[list[AutoFrame], FrameStreamParser]:
    parser = FrameStreamParser()
    frames: list[AutoFrame] = []
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        chunk = ser.read(max(ser.in_waiting, FRAME_SIZE))
        if chunk:
            frames.extend(parser.feed(chunk))
    return frames, parser


def run_e2e_suite(port: str, baud: int, baseline_s: float) -> int:
    print(f"=== Automotive Telemetry Gateway E2E Verification | {port} @ {baud} bps ===")
    try:
        ser = open_gateway_serial(port, baud)
    except serial.SerialException as exc:
        print(f"[ERR] Cannot open {port}: {exc}", file=sys.stderr)
        return 1

    results: list[tuple[str, bool, str]] = []
    seq = 1

    try:
        # Ensure clean 50 Hz baseline
        ser.write(build_cmd_set_rate(50, seq_num=seq).pack())
        seq += 1
        ser.write(build_cmd_clear(seq_num=seq).pack())
        seq += 1
        ser.flush()
        time.sleep(0.3)
        ser.reset_input_buffer()

        # ---- TC-01a: Baseline 50 Hz stream ----
        print(f"\n[TC-01a] Measuring 50 Hz stream stability for {baseline_s:.1f}s...")
        frames, parser = collect_frames(ser, baseline_s)
        tel_frames = [f for f in frames if f.msg_type == MSG_TELEMETRY]
        meas_hz = len(tel_frames) / baseline_s
        ok_1a = len(tel_frames) > 0 and parser.stats.loss_percent < 0.5 and parser.stats.crc_err == 0
        gw_crc_before = tel_frames[-1].gw_crc_err if tel_frames else 0
        results.append(
            (
                "TC-01a Baseline 50Hz",
                ok_1a,
                f"RX={len(tel_frames)}, Rate={meas_hz:.2f}Hz, Loss={parser.stats.loss_percent:.3f}%, PC_CRC_ERR={parser.stats.crc_err}",
            )
        )

        # ---- TC-01b: 100-frame 1-bit CRC Fault Injection ----
        inject_count = 100
        print(f"[TC-01b] Injecting {inject_count}x 1-bit CRC flips on ESP1...")
        ser.write(build_cmd_inject(FAULT_INJECT_CRC_FLIP, param=inject_count, seq_num=seq).pack())
        seq += 1
        ser.flush()
        # At 50 Hz, 100 corrupted frames take ~2.0s; wait 3.0s to collect post-injection telemetry
        inj_frames, inj_parser = collect_frames(ser, 3.0)
        inj_tel = [f for f in inj_frames if f.msg_type == MSG_TELEMETRY]
        gw_crc_after = inj_tel[-1].gw_crc_err if inj_tel else gw_crc_before
        gw_delta = (gw_crc_after - gw_crc_before) & 0xFFFF
        ok_1b = gw_delta >= inject_count and inj_parser.stats.crc_err == 0
        results.append(
            (
                "TC-01b CRC Fault Inject",
                ok_1b,
                f"GW rejected {gw_delta}/{inject_count} frames, PC received 0 corrupted frames (PC_CRC_ERR={inj_parser.stats.crc_err})",
            )
        )

        # ---- TC-02: Debounced P0118 Over-Temp (2s debounce) ----
        print("[TC-02]  Clearing DTCs, then injecting 125.0 C over-temp for 3s (verifying 2s debounce -> P0118)...")
        ser.write(build_cmd_clear(seq_num=seq).pack())
        seq += 1
        ser.flush()
        time.sleep(0.15)
        ser.reset_input_buffer()
        ser.write(build_cmd_inject(FAULT_INJECT_OVER_TEMP, param=3, seq_num=seq).pack())
        seq += 1
        ser.flush()
        early_frames, _ = collect_frames(ser, 1.0)
        late_frames, _ = collect_frames(ser, 2.5)
        early_p0118 = any((f.dtc_bitmask & DTC_BIT_P0118) for f in early_frames)
        late_p0118 = any((f.dtc_bitmask & DTC_BIT_P0118) for f in late_frames)
        ok_2 = (not early_p0118) and late_p0118
        results.append(
            (
                "TC-02  P0118 Debounce",
                ok_2,
                f"At 1.0s P0118={early_p0118} (expect False), at 3.5s P0118={late_p0118} (expect True)",
            )
        )

        # Wait for 3s temp injection to finish before clearing DTC
        time.sleep(0.5)

        # ---- TC-04a: Clear DTC Round-Trip Latency ----
        print("[TC-04a] Sending MSG_CMD_CLEAR and measuring Round-Trip Latency...")
        ser.reset_input_buffer()
        clear_seq = seq
        seq += 1
        t_tx = time.monotonic()
        ser.write(build_cmd_clear(seq_num=clear_seq).pack())
        ser.flush()

        latency_ms: float | None = None
        clear_parser = FrameStreamParser()
        t_deadline = t_tx + 1.0
        while time.monotonic() < t_deadline and latency_ms is None:
            chunk = ser.read(max(ser.in_waiting, FRAME_SIZE))
            if not chunk:
                continue
            for f in clear_parser.feed(chunk):
                if f.msg_type == MSG_DTC_EVENT and f.dtc_bitmask == 0:
                    latency_ms = (time.monotonic() - t_tx) * 1000.0
                    break
        ok_4a = latency_ms is not None and latency_ms < 100.0
        results.append(
            (
                "TC-04a Clear Latency",
                ok_4a,
                f"RTT = {latency_ms:.2f} ms (target < 100 ms)" if latency_ms is not None else "No ACK within 1000 ms",
            )
        )

        # ---- TC-04b: Dynamic Sample Rate Switching ----
        print("[TC-04b] Switching sample rate: 10 Hz -> 20 Hz -> 50 Hz...")
        rate_details: list[str] = []
        ok_4b = True
        for target_hz in (10, 20, 50):
            ser.write(build_cmd_set_rate(target_hz, seq_num=seq).pack())
            seq += 1
            ser.flush()
            time.sleep(0.35)
            ser.reset_input_buffer()
            rf, _ = collect_frames(ser, 2.0)
            rtel = [f for f in rf if f.msg_type == MSG_TELEMETRY]
            hz = len(rtel) / 2.0
            reported = rtel[-1].sample_rate if rtel else 0
            within_tol = abs(hz - target_hz) <= max(1.0, target_hz * 0.08) and reported == target_hz
            ok_4b = ok_4b and within_tol
            rate_details.append(f"{target_hz}Hz->{hz:.1f}Hz(rep={reported})")
        results.append(("TC-04b Dynamic Rate", ok_4b, ", ".join(rate_details)))

    finally:
        ser.close()

    print("\n================ E2E VERIFICATION REPORT ================")
    all_pass = True
    for name, passed, detail in results:
        status = "PASS" if passed else "FAIL"
        all_pass = all_pass and passed
        print(f"[{status}] {name:24s} | {detail}")
    print("=========================================================")
    return 0 if all_pass else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="Automated E2E HIL Test Suite (TC-01..TC-04)")
    ap.add_argument("--port", default=get_default_serial_port(), help="ESP2 Gateway serial port")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate")
    ap.add_argument("--baseline", type=float, default=5.0, help="Baseline 50 Hz test duration in seconds")
    args = ap.parse_args()
    return run_e2e_suite(port=args.port, baud=args.baud, baseline_s=args.baseline)


if __name__ == "__main__":
    raise SystemExit(main())
