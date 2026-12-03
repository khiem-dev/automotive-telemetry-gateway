"""Unit tests for the 32-byte binary protocol and CRC-16/CCITT-FALSE."""

import unittest

from protocol import (
    AutoFrame,
    DTC_BIT_P0118,
    FRAME_SIZE,
    MSG_TELEMETRY,
    calc_crc16_ccitt,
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
