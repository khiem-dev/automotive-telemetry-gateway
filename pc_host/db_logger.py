"""SQLite telemetry & DTC logger with CSV export (F08 / T3.4)."""

from __future__ import annotations

import csv
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

from protocol import AutoFrame, DTC_DESCRIPTIONS, decode_dtc_codes


def _utc_iso_now() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds")


class TelemetryDB:
    """Thread-safe (single-writer) SQLite logger matching the project schema."""

    def __init__(self, db_path: str | Path = "host_db.sqlite", batch_size: int = 50) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._batch_size = max(1, batch_size)
        self._pending_rows: list[tuple] = []
        self._active_dtcs: set[str] = set()
        self.total_telemetry_logged: int = 0

        self._conn = sqlite3.connect(str(self.db_path), check_same_thread=False)
        self._conn.execute("PRAGMA journal_mode=WAL;")
        self._conn.execute("PRAGMA synchronous=NORMAL;")
        self._init_schema()

    def _init_schema(self) -> None:
        self._conn.executescript(
            """
            CREATE TABLE IF NOT EXISTS telemetry_logs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                pc_time TEXT NOT NULL,
                ecu_ms INTEGER NOT NULL,
                seq_num INTEGER NOT NULL,
                rpm INTEGER,
                coolant_temp REAL,
                accel_x REAL,
                accel_y REAL,
                accel_z REAL,
                crc_valid INTEGER DEFAULT 1
            );

            CREATE TABLE IF NOT EXISTS dtc_history (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                dtc_code TEXT NOT NULL,
                description TEXT,
                status TEXT NOT NULL,
                triggered_at TEXT NOT NULL,
                cleared_at TEXT
            );
            """
        )
        self._conn.commit()

    def log_telemetry(self, frame: AutoFrame, crc_valid: int = 1) -> None:
        """Buffer a decoded telemetry frame and commit in batches."""
        self._pending_rows.append(
            (
                _utc_iso_now(),
                frame.timestamp_ms,
                frame.seq_num,
                frame.rpm,
                round(frame.coolant_c_x10 / 10.0, 1),
                round(frame.accel_x_mg / 1000.0, 3),
                round(frame.accel_y_mg / 1000.0, 3),
                round(frame.accel_z_mg / 1000.0, 3),
                crc_valid,
            )
        )
        self.total_telemetry_logged += 1
        if len(self._pending_rows) >= self._batch_size:
            self.flush()

    def update_dtc_bitmask(self, bitmask: int) -> tuple[list[str], list[str]]:
        """Record newly triggered or cleared DTCs in dtc_history.

        Returns (newly_triggered_codes, newly_cleared_codes).
        """
        current = set(decode_dtc_codes(bitmask))
        triggered = sorted(current - self._active_dtcs)
        cleared = sorted(self._active_dtcs - current)
        now = _utc_iso_now()

        for code in triggered:
            self._conn.execute(
                """
                INSERT INTO dtc_history (dtc_code, description, status, triggered_at, cleared_at)
                VALUES (?, ?, 'ACTIVE', ?, NULL)
                """,
                (code, DTC_DESCRIPTIONS.get(code, "Unknown DTC"), now),
            )

        for code in cleared:
            self._conn.execute(
                """
                UPDATE dtc_history
                SET status = 'CLEARED', cleared_at = ?
                WHERE dtc_code = ? AND status = 'ACTIVE'
                """,
                (now, code),
            )

        if triggered or cleared:
            self._conn.commit()

        self._active_dtcs = current
        return triggered, cleared

    def flush(self) -> None:
        """Flush buffered telemetry rows to SQLite."""
        if not self._pending_rows:
            return
        self._conn.executemany(
            """
            INSERT INTO telemetry_logs
                (pc_time, ecu_ms, seq_num, rpm, coolant_temp, accel_x, accel_y, accel_z, crc_valid)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            self._pending_rows,
        )
        self._pending_rows.clear()
        self._conn.commit()

    def fetch_recent_dtc_history(self, limit: int = 50) -> list[tuple]:
        self.flush()
        cur = self._conn.execute(
            """
            SELECT id, dtc_code, description, status, triggered_at, cleared_at
            FROM dtc_history
            ORDER BY id DESC
            LIMIT ?
            """,
            (limit,),
        )
        return cur.fetchall()

    def export_telemetry_csv(self, csv_path: str | Path) -> int:
        self.flush()
        out = Path(csv_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        cur = self._conn.execute(
            """
            SELECT id, pc_time, ecu_ms, seq_num, rpm, coolant_temp, accel_x, accel_y, accel_z, crc_valid
            FROM telemetry_logs
            ORDER BY id ASC
            """
        )
        rows = cur.fetchall()
        with out.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(
                ["id", "pc_time", "ecu_ms", "seq_num", "rpm", "coolant_temp_c", "accel_x_g", "accel_y_g", "accel_z_g", "crc_valid"]
            )
            writer.writerows(rows)
        return len(rows)

    def export_dtc_csv(self, csv_path: str | Path) -> int:
        self.flush()
        out = Path(csv_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        cur = self._conn.execute(
            """
            SELECT id, dtc_code, description, status, triggered_at, cleared_at
            FROM dtc_history
            ORDER BY id ASC
            """
        )
        rows = cur.fetchall()
        with out.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(["id", "dtc_code", "description", "status", "triggered_at", "cleared_at"])
            writer.writerows(rows)
        return len(rows)

    def close(self) -> None:
        self.flush()
        self._conn.close()
