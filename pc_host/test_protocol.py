"""Unit tests for the 32-byte binary protocol, CRC-16/CCITT-FALSE, commands, and SQLite logger."""

import tempfile
import unittest
from pathlib import Path

from db_logger import TelemetryDB
from protocol import (
    AutoFrame,
    DTC_BIT_C0035,
    DTC_BIT_P0118,
    FAULT_INJECT_CRC_FLIP,
    FRAME_SIZE,
    FrameStreamParser,
    MSG_CMD_CLEAR,
    MSG_CMD_INJECT,
    MSG_CMD_SETRATE,
    MSG_TELEMETRY,
    build_cmd_clear,
    build_cmd_inject,
    build_cmd_set_rate,
    calc_crc16_ccitt,
    format_dtc_bitmask,
)

# Official standard check value for CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
STANDARD_CRC_INPUT = b"123456789"
STANDARD_CRC_EXPECTED = 0x29B1


class TestProtocol(unittest.TestCase):
    def test_crc16_standard_vector(self) -> None:
        self.assertEqual(calc_crc16_ccitt(STANDARD_CRC_INPUT), STANDARD_CRC_EXPECTED)

    def test_pack_unpack_roundtrip(self) -> None:
        original = AutoFrame(
            msg_type=MSG_TELEMETRY,
            seq_num=42,
            timestamp_ms=123456,
            rpm=3500,
            coolant_c_x10=1055,
            accel_x_mg=-120,
            accel_y_mg=45,
            accel_z_mg=980,
            dtc_bitmask=DTC_BIT_P0118,
            sample_rate=50,
        )
        raw = original.pack()
        self.assertEqual(len(raw), FRAME_SIZE)
        decoded = AutoFrame.unpack(raw)
        self.assertEqual(decoded, original)

    def test_single_bit_flip_detected_everywhere(self) -> None:
        """Flipping any single bit across all 32 bytes must be rejected."""
        frame = AutoFrame(seq_num=1, rpm=2500, coolant_c_x10=900)
        valid_raw = frame.pack()

        for byte_idx in range(FRAME_SIZE):
            for bit_idx in range(8):
                corrupted = bytearray(valid_raw)
                corrupted[byte_idx] ^= (1 << bit_idx)
                with self.assertRaises(ValueError):
                    AutoFrame.unpack(bytes(corrupted))

    def test_stream_parser_resync_and_fragmentation(self) -> None:
        """Stream parser must recover from leading noise, false 0xAA, and 1-byte chunks."""
        parser = FrameStreamParser()
        f1 = AutoFrame(seq_num=10, rpm=2000, coolant_c_x10=880)
        f2 = AutoFrame(seq_num=11, rpm=2500, coolant_c_x10=910)
        raw_stream = b"\x00\xFF\xAA\x12\x34" + f1.pack() + b"\x99" + f2.pack()

        decoded: list[AutoFrame] = []
        for b in raw_stream:
            decoded.extend(parser.feed(bytes([b])))

        self.assertEqual(decoded, [f1, f2])
        self.assertEqual(parser.stats.rx_ok, 2)
        self.assertEqual(parser.stats.dropped, 0)
        self.assertEqual(parser.stats.crc_err, 0)

    def test_stream_parser_detects_crc_error_and_drops_with_wraparound(self) -> None:
        """Stream parser must count CRC errors and dropped packets across 16-bit wrap."""
        parser = FrameStreamParser()
        f1 = AutoFrame(seq_num=65535, rpm=3000, coolant_c_x10=900)
        bad = bytearray(AutoFrame(seq_num=0, rpm=3100, coolant_c_x10=905).pack())
        bad[8] ^= 0x01  # Corrupt RPM bit while keeping SOF/EOF intact
        f3 = AutoFrame(seq_num=1, rpm=3200, coolant_c_x10=910)

        decoded = parser.feed(f1.pack() + bytes(bad) + f3.pack())
        self.assertEqual(decoded, [f1, f3])
        self.assertEqual(parser.stats.rx_ok, 2)
        self.assertEqual(parser.stats.crc_err, 1)
        self.assertEqual(parser.stats.dropped, 1)
        self.assertEqual(format_dtc_bitmask(DTC_BIT_P0118), "P0118")
        self.assertEqual(format_dtc_bitmask(0), "NONE")

    def test_command_builders_and_gw_crc_err(self) -> None:
        """Command frames must pack/unpack cleanly and gw_crc_err must decode LE uint16."""
        cmd_clear = AutoFrame.unpack(build_cmd_clear(seq_num=7).pack())
        self.assertEqual(cmd_clear.msg_type, MSG_CMD_CLEAR)
        self.assertEqual(cmd_clear.seq_num, 7)

        cmd_rate = AutoFrame.unpack(build_cmd_set_rate(20, seq_num=8).pack())
        self.assertEqual(cmd_rate.msg_type, MSG_CMD_SETRATE)
        self.assertEqual(cmd_rate.sample_rate, 20)
        with self.assertRaises(ValueError):
            build_cmd_set_rate(33)

        cmd_inj = AutoFrame.unpack(build_cmd_inject(FAULT_INJECT_CRC_FLIP, param=100, seq_num=9).pack())
        self.assertEqual(cmd_inj.msg_type, MSG_CMD_INJECT)
        self.assertEqual(cmd_inj.reserved[0], FAULT_INJECT_CRC_FLIP)
        self.assertEqual(cmd_inj.reserved[1], 100)

        tel = AutoFrame(reserved=(312).to_bytes(2, "little") + b"\x00" * 6)
        self.assertEqual(AutoFrame.unpack(tel.pack()).gw_crc_err, 312)

    def test_sqlite_logger_and_csv_export(self) -> None:
        """TelemetryDB must persist telemetry, track DTC ACTIVE->CLEARED, and export CSV."""
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "test.sqlite"
            db = TelemetryDB(db_path, batch_size=2)
            try:
                f1 = AutoFrame(seq_num=1, timestamp_ms=20, rpm=3000, coolant_c_x10=1085, accel_z_mg=1000)
                f2 = AutoFrame(seq_num=2, timestamp_ms=40, rpm=3100, coolant_c_x10=920, accel_z_mg=1005)
                db.log_telemetry(f1)
                db.log_telemetry(f2)

                trig, clr = db.update_dtc_bitmask(DTC_BIT_P0118 | DTC_BIT_C0035)
                self.assertEqual(trig, ["C0035", "P0118"])
                self.assertEqual(clr, [])

                trig2, clr2 = db.update_dtc_bitmask(0)
                self.assertEqual(trig2, [])
                self.assertEqual(clr2, ["C0035", "P0118"])

                tel_csv = Path(tmp) / "telemetry.csv"
                dtc_csv = Path(tmp) / "dtc.csv"
                self.assertEqual(db.export_telemetry_csv(tel_csv), 2)
                self.assertEqual(db.export_dtc_csv(dtc_csv), 2)
                self.assertIn("108.5", tel_csv.read_text(encoding="utf-8"))
                self.assertIn("CLEARED", dtc_csv.read_text(encoding="utf-8"))
            finally:
                db.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
