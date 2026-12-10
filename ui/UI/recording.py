"""Recording: CSV rows, the crash-safe session spooler and launch files.

Session recording (start/pause/stop in the UI) goes through CsvSpooler: rows
are journaled to SQLite first and appended to the CSV in batches, so a crash
loses nothing that reached the journal; unfinished sessions are flushed on the
next start.

Launch files are the DAQ's idea, done here because the board has no storage:
a 15 s pre-roll ring of decoded samples is kept all the time; when the
igniter ON command is acknowledged or the board leaves Idle, a file is opened
in Data/LAUNCH/, the pre-roll written, and rows follow live until 20 s after
the board is back to Idle/Complete (hard cap 120 s).
"""
from __future__ import annotations

import csv
import io
import math
import sqlite3
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from queue import Empty, Queue
from typing import Callable, Optional

CSV_COLUMNS = [
    "utc_iso", "utc_epoch_s", "time_synced", "time_source", "board_us", "block_seq", "ad_channel",
    "ch0_v", "ch1_v", "kg1000_kg", "kg50_kg", "load_kg", "pressure_raw", "pressure_psi", "state", "outputs",
    "mcu_temp_c", "adc_temp_c",
]
CSV_HEADER_LINE = ",".join(CSV_COLUMNS) + "\n"


def utc_iso(utc_us: int) -> str:
    secs, us = divmod(int(utc_us), 1_000_000)
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(secs)) + f".{us:06d}Z"


def _f(v: Optional[float], fmt: str) -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return ""
    return format(v, fmt)


class RowBuilder:
    """Sample -> CSV line, carrying the last known value of each AD channel."""

    def __init__(self) -> None:
        self.ch0_v: Optional[float] = None
        self.ch1_v: Optional[float] = None
        # STM32 and AD7193 chip temperatures of the newest STATUS (None: not known).
        self.mcu_temp_c: Optional[float] = None
        self.adc_temp_c: Optional[float] = None

    def line(self, s, load_kg: float, psi: float, state: int, outputs: int,
             kg1000: float = math.nan, kg50: float = math.nan, time_source: str = "local") -> str:
        """load_kg is the 1000 kg reading with the KG50 unloading added
        (thrust_load.ThrustLoad, the GS definition); kg1000/kg50 are the cells.
        time_source is "network" when utc is on the GS network clock."""
        if s.channel == 0:
            self.ch0_v = s.volts
        elif s.channel == 1:
            self.ch1_v = s.volts
        return ",".join((
            utc_iso(s.utc_us), f"{s.utc_us / 1e6:.6f}", "1" if s.synced else "0", time_source, str(s.board_us),
            str(s.block_seq), str(s.channel), _f(self.ch0_v, ".9e"), _f(self.ch1_v, ".9e"),
            _f(kg1000, ".4f"), _f(kg50, ".4f"), _f(load_kg, ".4f"), "" if s.iadc is None else str(s.iadc), _f(psi, ".3f"), str(state), str(outputs),
            _f(self.mcu_temp_c, ".1f"), _f(self.adc_temp_c, ".1f"),
        )) + "\n"


def parse_csv(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


class CsvSpooler:
    """Writer thread: queue -> SQLite journal -> CSV (crash recovery on start)."""

    def __init__(self, db_path: Path):
        self._db_path = Path(db_path)
        self._q: Queue = Queue()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._active_session_id: Optional[int] = None
        self._lock = threading.Lock()
        self.rows_written = 0
        self.bytes_written = 0
        self.last_write_wall: Optional[float] = None
        self.errors = 0
        self.last_error = ""
        self.csv_path: Optional[Path] = None

    def snapshot(self) -> dict:
        with self._lock:
            return {"rows": self.rows_written, "bytes": self.bytes_written, "last_write": self.last_write_wall,
                    "errors": self.errors, "last_error": self.last_error,
                    "path": str(self.csv_path) if self.csv_path else None}

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="csv-spooler", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._q.put(("shutdown",))
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._thread = None

    def cleanup_storage(self) -> None:
        """Remove the journal when no session is unfinished."""
        if self._thread is not None and self._thread.is_alive():
            return
        if not self._db_path.exists():
            return
        try:
            conn = sqlite3.connect(self._db_path, timeout=2.0)
            try:
                row = conn.execute("SELECT COUNT(1) FROM sqlite_master WHERE type='table' AND name='sessions';").fetchone()
                if row and int(row[0]) > 0:
                    unfinished = conn.execute("SELECT COUNT(1) FROM sessions WHERE finalized=0;").fetchone()
                    if unfinished and int(unfinished[0]) > 0:
                        return
            finally:
                conn.close()
        except Exception:
            return
        for p in (self._db_path, Path(str(self._db_path) + "-wal"), Path(str(self._db_path) + "-shm")):
            try:
                p.unlink(missing_ok=True)
            except Exception:
                pass

    def start_session(self, csv_path: Path) -> None:
        p = Path(csv_path).expanduser()
        with self._lock:
            self.csv_path = p
            self.rows_written = 0
            self.bytes_written = 0
            self.last_write_wall = None
            self.errors = 0
            self.last_error = ""
        self._q.put(("start_session", str(p)))

    def stop_session(self) -> None:
        self._q.put(("stop_session",))

    def enqueue_line(self, line: str) -> None:
        self._q.put(("row", line))

    def enqueue_lines(self, lines: list[str]) -> None:
        if lines:
            self._q.put(("rows", lines))

    def flush_now(self) -> None:
        self._q.put(("flush_now",))

    # --- writer thread ---
    @staticmethod
    def _init_db(conn: sqlite3.Connection) -> None:
        conn.execute("PRAGMA journal_mode=WAL;")
        conn.execute("PRAGMA synchronous=FULL;")
        conn.execute("""CREATE TABLE IF NOT EXISTS sessions(
            id INTEGER PRIMARY KEY AUTOINCREMENT, csv_path TEXT NOT NULL, started_at TEXT NOT NULL,
            ended_at TEXT, last_flushed_row_id INTEGER NOT NULL DEFAULT 0, finalized INTEGER NOT NULL DEFAULT 0);""")
        conn.execute("""CREATE TABLE IF NOT EXISTS rows(
            id INTEGER PRIMARY KEY AUTOINCREMENT, session_id INTEGER NOT NULL, line TEXT NOT NULL);""")
        conn.commit()

    def _note_error(self, e: Exception) -> None:
        with self._lock:
            self.errors += 1
            self.last_error = str(e)

    def _flush_session(self, conn: sqlite3.Connection, sid: int, *, count: bool) -> int:
        row = conn.execute("SELECT csv_path, last_flushed_row_id FROM sessions WHERE id=?;", (sid,)).fetchone()
        if row is None:
            return 0
        path = Path(row[0])
        pending = conn.execute("SELECT id, line FROM rows WHERE session_id=? AND id>? ORDER BY id LIMIT 20000;",
                               (sid, int(row[1] or 0))).fetchall()
        path.parent.mkdir(parents=True, exist_ok=True)
        new_file = not path.exists() or path.stat().st_size == 0
        if not pending and not new_file:
            return 0
        text = (CSV_HEADER_LINE if new_file else "") + "".join(r[1] for r in pending)
        with open(path, "a", newline="") as f:
            f.write(text)
            f.flush()
        if pending:
            conn.execute("UPDATE sessions SET last_flushed_row_id=? WHERE id=?;", (int(pending[-1][0]), sid))
            conn.commit()
        if count:
            with self._lock:
                self.rows_written += len(pending)
                self.bytes_written += len(text.encode())
                self.last_write_wall = time.time()
        return len(pending)

    def _drain_and_finalize(self, conn: sqlite3.Connection, sid: int, *, count: bool) -> None:
        while self._flush_session(conn, sid, count=count) > 0:
            pass
        conn.execute("UPDATE sessions SET finalized=1, ended_at=COALESCE(ended_at, ?) WHERE id=?;",
                     (datetime.now().isoformat(timespec="seconds"), sid))
        conn.commit()

    def _recover_pending(self, conn: sqlite3.Connection) -> None:
        for (sid,) in conn.execute("SELECT id FROM sessions WHERE finalized=0 ORDER BY id;").fetchall():
            self._drain_and_finalize(conn, sid, count=False)

    def _insert(self, conn: sqlite3.Connection, sid: int, batch: list[str]) -> None:
        conn.executemany("INSERT INTO rows(session_id, line) VALUES (?, ?);", [(sid, ln) for ln in batch])
        conn.commit()

    def _run(self) -> None:
        self._db_path.parent.mkdir(parents=True, exist_ok=True)
        conn = sqlite3.connect(self._db_path, timeout=5.0)
        try:
            self._init_db(conn)
            self._recover_pending(conn)
            batch: list[str] = []
            last_flush = time.monotonic()
            while (not self._stop.is_set()) or (not self._q.empty()) or batch:
                try:
                    msg = self._q.get(timeout=0.05)
                except Empty:
                    msg = None
                try:
                    if msg is not None:
                        kind = msg[0]
                        if kind == "start_session":
                            if self._active_session_id is not None:
                                self._drain_and_finalize(conn, self._active_session_id, count=True)
                            cur = conn.execute("INSERT INTO sessions(csv_path, started_at) VALUES (?, ?);",
                                               (msg[1], datetime.now().isoformat(timespec="seconds")))
                            conn.commit()
                            self._active_session_id = int(cur.lastrowid)
                            self._flush_session(conn, self._active_session_id, count=True)  # header
                        elif kind == "stop_session":
                            if self._active_session_id is not None:
                                if batch:
                                    self._insert(conn, self._active_session_id, batch)
                                    batch.clear()
                                self._drain_and_finalize(conn, self._active_session_id, count=True)
                                self._active_session_id = None
                        elif kind == "row":
                            if self._active_session_id is not None:
                                batch.append(msg[1])
                        elif kind == "rows":
                            if self._active_session_id is not None:
                                batch.extend(msg[1])
                        elif kind == "flush_now":
                            last_flush = 0.0
                    now = time.monotonic()
                    if now - last_flush >= 0.25 or (self._stop.is_set() and batch):
                        if self._active_session_id is not None:
                            if batch:
                                self._insert(conn, self._active_session_id, batch)
                                batch.clear()
                            self._flush_session(conn, self._active_session_id, count=True)
                        else:
                            batch.clear()
                        last_flush = now
                except Exception as e:  # keep the writer alive; the journal keeps the rows
                    self._note_error(e)
                    time.sleep(0.1)
            if self._active_session_id is not None:
                try:
                    self._drain_and_finalize(conn, self._active_session_id, count=True)
                except Exception as e:
                    self._note_error(e)
                self._active_session_id = None
        finally:
            conn.close()


# ---------------------------------------------------------------------------
# Launch files
# ---------------------------------------------------------------------------

ARMED = "armed"
OPEN = "open"
DRAINING = "draining"
CLOSED = "closed"      # closed, waiting for the board to be Idle before re-arming


class LaunchRecorder:
    PRE_ROLL_S = 15.0
    POST_S = 20.0
    CAP_S = 120.0

    def __init__(self, directory: Path, *, clock: Callable[[], float] = time.monotonic,
                 utc_now: Callable[[], float] = time.time,
                 on_event: Optional[Callable[[str, str, dict], None]] = None) -> None:
        self.directory = Path(directory)
        self._clock = clock
        self._utc_now = utc_now
        self._on_event = on_event
        self._ring: deque[tuple[int, str]] = deque()
        self.phase = ARMED
        self.path: Optional[Path] = None
        self.last_closed: Optional[str] = None
        self.rows = 0
        self.bytes = 0
        self.errors = 0
        self.last_write_wall: Optional[float] = None
        self._file: Optional[io.TextIOBase] = None
        self._opened_at = 0.0
        self._drain_from: Optional[float] = None
        self._last_flush = 0.0
        self._state = 0
        self.close_reason = ""
        self._closed_at: Optional[float] = None
        # GS launch window (monotonic): the file stays open until this.
        self._gs_until: Optional[float] = None
        self._gs_t0: Optional[float] = None

    # -- inputs --
    def add_lines(self, items: list[tuple[int, str]]) -> None:
        """(board_us, csv line) in order."""
        if not items:
            return
        ring = self._ring
        if ring and items[0][0] < ring[-1][0] - 1_000_000:
            ring.clear()  # board time went backwards: it restarted
        ring.extend(items)
        cutoff = ring[-1][0] - int(self.PRE_ROLL_S * 1e6)
        while ring and ring[0][0] < cutoff:
            ring.popleft()
        if self._file is not None:
            self._write("".join(line for _, line in items), len(items))

    def on_state(self, state: int) -> None:
        prev, self._state = self._state, int(state)
        if self.phase == ARMED and self._state in (1, 2, 3):
            self.trigger(f"board state {self._state}")
        elif self.phase == OPEN and self._state in (0, 4) and (prev in (1, 2, 3) or self._gs_until is None):
            # A local sequence ended (a GS-opened file with an idle board
            # stays open until the GS window ends instead).
            self.phase = DRAINING
            self._drain_from = self._clock()
        elif self.phase == DRAINING and self._state in (1, 2, 3):
            self.phase = OPEN
            self._drain_from = None
        elif self.phase == CLOSED and self._state == 0:
            self.phase = ARMED

    def gs_clock(self, t0_utc: Optional[float]) -> None:
        """The GS launch clock: T0 (host UTC s), or None when it is idle. The file
        opens when the station launches, at most PRE_ROLL_S before T0, and stays
        open to T0 + POST_S, the DAQ's launch-file window. The T0 is kept on the
        monotonic clock: losing the station or setting this computer's clock
        during the countdown changes nothing."""
        if t0_utc is None:
            # Reset before the file opened: no launch. A window already opened
            # stays until its T0 + POST_S, as on the DAQ.
            self._gs_t0 = None
            return
        self._gs_t0 = self._clock() + (t0_utc - self._utc_now())
        self._gs_window()

    def _gs_window(self) -> None:
        now, t0 = self._clock(), self._gs_t0
        if t0 is None or now < t0 - self.PRE_ROLL_S:
            return
        if now > t0 + self.POST_S:
            self._gs_t0 = None
            return
        # T0 can move earlier once (t_minus -> t_plus): the latest T0 decides.
        self._gs_until = t0 + self.POST_S
        if self.phase in (ARMED, DRAINING):
            self.trigger("GS launch")
        elif self.phase == CLOSED and self._file is None:
            self.phase = ARMED
            self.trigger("GS launch")

    def trigger(self, reason: str) -> None:
        if self.phase == ARMED:
            self._open(reason)
        elif self.phase == DRAINING:
            self.phase = OPEN
            self._drain_from = None

    def tick(self) -> None:
        if self._file is None:
            self._gs_window()
        if self._file is None:
            return
        now = self._clock()
        gs_open = self._gs_until is not None and now < self._gs_until
        if (self.phase == DRAINING and self._drain_from is not None and now - self._drain_from >= self.POST_S
                and not gs_open):
            self._close("window ended")
            return
        if (self.phase == OPEN and self._gs_until is not None and not gs_open
                and self._state in (0, 4) and self._drain_from is None):
            self._close("GS launch window ended")
            return
        if now - self._opened_at >= self.CAP_S:
            self._close("120 s cap")
            return
        if now - self._last_flush >= 0.25:
            try:
                self._file.flush()
            except Exception:
                self.errors += 1
            self._last_flush = now

    def close(self) -> None:
        if self._file is not None:
            self._close("UI closing")

    # -- outputs --
    @property
    def label(self) -> str:
        if self.phase == OPEN:
            return "Launch file open"
        if self.phase == DRAINING:
            return "Window ended; draining"
        if self.phase == CLOSED or (self.phase == ARMED and self.last_closed and self._recently_closed()):
            return f"Launch file closed: {self.last_closed}"
        return "Launch file armed"

    def _recently_closed(self) -> bool:
        return self._closed_at is not None and self._clock() - self._closed_at < 30.0

    def snapshot(self) -> dict:
        return {"phase": self.phase, "label": self.label, "path": str(self.path) if self.path else None,
                "last_closed": self.last_closed, "rows": self.rows, "bytes": self.bytes, "errors": self.errors,
                "pre_roll_rows": len(self._ring), "last_write": self.last_write_wall}

    # -- internals --
    def _next_path(self) -> Path:
        stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime(self._utc_now()))
        n = 1
        while True:
            p = self.directory / f"HTF_LAUNCH_{stamp}_{n:03d}.csv"
            if not p.exists():
                return p
            n += 1

    def _write(self, text: str, nrows: int) -> None:
        try:
            self._file.write(text)
            self.rows += nrows
            self.bytes += len(text)
            self.last_write_wall = self._utc_now()
        except Exception:
            self.errors += 1

    def _open(self, reason: str) -> None:
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            self.path = self._next_path()
            self._file = open(self.path, "w", newline="")
        except Exception as e:
            self.errors += 1
            self._event("launch_file_error", f"Could not open launch file: {e}", {})
            return
        self.rows = 0
        self.bytes = 0
        self.phase = OPEN
        self._opened_at = self._clock()
        self._last_flush = self._opened_at
        self._drain_from = None
        pre = list(self._ring)
        self._write(CSV_HEADER_LINE, 0)
        self._write("".join(line for _, line in pre), len(pre))
        self._event("launch_file_open", f"Launch file opened: {self.path.name}",
                    {"path": str(self.path), "reason": reason, "pre_roll_rows": len(pre)})

    def _close(self, reason: str) -> None:
        try:
            self._file.flush()
            self._file.close()
        except Exception:
            self.errors += 1
        self._file = None
        self._gs_until = None
        self.last_closed = self.path.name if self.path else None
        self.close_reason = reason
        self._closed_at = self._clock()
        self.phase = ARMED if self._state == 0 else CLOSED
        self._event("launch_file_close", f"Launch file closed: {self.last_closed} ({reason})",
                    {"path": str(self.path), "rows": self.rows, "bytes": self.bytes, "reason": reason})

    def _event(self, kind: str, message: str, extra: dict) -> None:
        if self._on_event is not None:
            try:
                self._on_event(kind, message, extra)
            except Exception:
                pass
