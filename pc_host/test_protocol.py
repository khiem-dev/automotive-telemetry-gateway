"""Unit tests for the 32-byte binary protocol and CRC-16/CCITT-FALSE."""

import unittest

from protocol import (
    AutoFrame,
    DTC_BIT_P0118,
    FRAME_SIZE,
    FrameStreamParser,
    MSG_TELEMETRY,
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
