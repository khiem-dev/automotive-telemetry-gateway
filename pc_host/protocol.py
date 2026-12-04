"""Binary frame protocol (32-byte fixed size) shared with ESP32 firmware."""

import struct
from dataclasses import dataclass

# Framing delimiters used to resynchronize on a raw UART byte stream.
FRAME_SOF = 0xAA
FRAME_EOF = 0x55
FRAME_SIZE = 32
FRAME_RESERVED_LEN = 8
FRAME_CRC_PAYLOAD_LEN = 29  # Bytes 0..28 covered by CRC-16

# CRC-16/CCITT-FALSE parameters (must match common/protocol.h exactly).
CRC16_CCITT_INIT = 0xFFFF
CRC16_CCITT_POLY = 0x1021
CRC16_MSB_MASK = 0x8000
CRC16_MASK_16BIT = 0xFFFF
BITS_PER_BYTE = 8

# Little-Endian ('<') layout matching packed C struct auto_frame_t (32 bytes):
# B:sof, B:msg_type, H:seq_num, I:timestamp_ms, H:rpm,
# h:coolant_c_x10, h:accel_x_mg, h:accel_y_mg, h:accel_z_mg,
# H:dtc_bitmask, B:sample_rate, 8s:reserved, H:crc16, B:eof
FRAME_PAYLOAD_FMT = "<BBHIHhhhhHB8s"
FRAME_TRAILER_FMT = "<HB"
FRAME_FMT = FRAME_PAYLOAD_FMT + "HB"

assert struct.calcsize(FRAME_PAYLOAD_FMT) == FRAME_CRC_PAYLOAD_LEN
assert struct.calcsize(FRAME_FMT) == FRAME_SIZE

# Message types
MSG_TELEMETRY = 0x01
MSG_DTC_EVENT = 0x02
MSG_CMD_CLEAR = 0x10
MSG_CMD_SETRATE = 0x11
MSG_CMD_INJECT = 0x12

# DTC bitmask flags
DTC_BIT_P0118 = 1 << 0
DTC_BIT_P0219 = 1 << 1
DTC_BIT_C0035 = 1 << 2
DTC_BIT_U0100 = 1 << 3


def calc_crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (test vector: b'123456789' -> 0x29B1)."""
    crc = CRC16_CCITT_INIT
    for byte in data:
        crc ^= (byte << BITS_PER_BYTE)
        for _ in range(BITS_PER_BYTE):
            if crc & CRC16_MSB_MASK:
                crc = ((crc << 1) ^ CRC16_CCITT_POLY) & CRC16_MASK_16BIT
            else:
                crc = (crc << 1) & CRC16_MASK_16BIT
    return crc


@dataclass
class AutoFrame:
    """Decoded representation of a 32-byte automotive telemetry/command frame."""

    msg_type: int = MSG_TELEMETRY
    seq_num: int = 0
    timestamp_ms: int = 0
    rpm: int = 0
    coolant_c_x10: int = 0
    accel_x_mg: int = 0
    accel_y_mg: int = 0
    accel_z_mg: int = 0
    dtc_bitmask: int = 0
    sample_rate: int = 50
    reserved: bytes = b"\x00" * FRAME_RESERVED_LEN

    def pack(self) -> bytes:
        """Serialize fields into a 32-byte binary frame with CRC-16 and SOF/EOF."""
        padded_reserved = self.reserved[:FRAME_RESERVED_LEN].ljust(FRAME_RESERVED_LEN, b"\x00")
        payload = struct.pack(
            FRAME_PAYLOAD_FMT,
            FRAME_SOF,
            self.msg_type,
            self.seq_num,
            self.timestamp_ms,
            self.rpm,
            self.coolant_c_x10,
            self.accel_x_mg,
            self.accel_y_mg,
            self.accel_z_mg,
            self.dtc_bitmask,
            self.sample_rate,
            padded_reserved,
        )
        crc = calc_crc16_ccitt(payload)
        return payload + struct.pack(FRAME_TRAILER_FMT, crc, FRAME_EOF)

    @classmethod
    def unpack(cls, raw: bytes) -> "AutoFrame":
        """Validate delimiters and CRC-16, then decode a 32-byte binary frame."""
        if len(raw) != FRAME_SIZE:
            raise ValueError(f"Invalid frame size: {len(raw)} (expected {FRAME_SIZE})")

        fields = struct.unpack(FRAME_FMT, raw)
        sof, msg_type, seq, ts, rpm, temp, ax, ay, az, dtc, rate, res, crc, eof = fields

        if sof != FRAME_SOF or eof != FRAME_EOF:
            raise ValueError(f"Invalid delimiters: SOF=0x{sof:02X}, EOF=0x{eof:02X}")

        expected_crc = calc_crc16_ccitt(raw[:FRAME_CRC_PAYLOAD_LEN])
        if crc != expected_crc:
            raise ValueError(f"CRC mismatch: got 0x{crc:04X}, expected 0x{expected_crc:04X}")

        return cls(
            msg_type=msg_type,
            seq_num=seq,
            timestamp_ms=ts,
            rpm=rpm,
            coolant_c_x10=temp,
            accel_x_mg=ax,
            accel_y_mg=ay,
            accel_z_mg=az,
            dtc_bitmask=dtc,
            sample_rate=rate,
            reserved=res,
        )


DTC_NAMES = (
    (DTC_BIT_P0118, "P0118"),
    (DTC_BIT_P0219, "P0219"),
    (DTC_BIT_C0035, "C0035"),
    (DTC_BIT_U0100, "U0100"),
)


def format_dtc_bitmask(bitmask: int) -> str:
    """Return comma-separated OBD-II DTC codes for active bits, or 'NONE'."""
    active = [name for bit, name in DTC_NAMES if bitmask & bit]
    return ",".join(active) if active else "NONE"


@dataclass
class StreamStats:
    """Link health counters tracked by FrameStreamParser."""

    rx_ok: int = 0
    crc_err: int = 0
    dropped: int = 0
    resync_bytes: int = 0

    @property
    def total_expected(self) -> int:
        return self.rx_ok + self.dropped

    @property
    def loss_percent(self) -> float:
        total = self.total_expected
        return (100.0 * self.dropped / total) if total > 0 else 0.0


class FrameStreamParser:
    """Sliding-buffer binary stream parser that extracts 32-byte 0xAA..0x55 frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._last_seq: int | None = None
        self.stats = StreamStats()

    def feed(self, chunk: bytes) -> list[AutoFrame]:
        """Append incoming UART bytes and return all valid frames decoded so far."""
        if not chunk:
            return []

        self._buf.extend(chunk)
        frames: list[AutoFrame] = []

        while len(self._buf) >= FRAME_SIZE:
            sof_idx = self._buf.find(FRAME_SOF)
            if sof_idx == -1:
                self.stats.resync_bytes += len(self._buf)
                self._buf.clear()
                break

            if sof_idx > 0:
                self.stats.resync_bytes += sof_idx
                del self._buf[:sof_idx]
                if len(self._buf) < FRAME_SIZE:
                    break

            candidate = bytes(self._buf[:FRAME_SIZE])
            if candidate[-1] != FRAME_EOF:
                # False SOF inside noise/payload: slide by 1 byte to resynchronize.
                self.stats.resync_bytes += 1
                del self._buf[:1]
                continue

            try:
                frame = AutoFrame.unpack(candidate)
            except ValueError:
                # Delimiters matched (0xAA..0x55) but CRC failed: count CRC error and slide by 1 byte.
                self.stats.crc_err += 1
                del self._buf[:1]
                continue

            del self._buf[:FRAME_SIZE]
            self.stats.rx_ok += 1

            if self._last_seq is not None and frame.msg_type == MSG_TELEMETRY:
                delta = (frame.seq_num - self._last_seq) & 0xFFFF
                if delta > 1:
                    self.stats.dropped += delta - 1
            if frame.msg_type == MSG_TELEMETRY:
                self._last_seq = frame.seq_num

            frames.append(frame)

        return frames
