"""Thread-safe BENCH6 serial driver for unattended sequences. No Qt.

A background thread owns the port: it pings every 0.35 s (the board faults any
operation after 1.5 s without a ping), records every line with host UTC, and
sends X the moment the abort event is set. Commands block the caller until the
board reports DONE followed by an IDLE status, or raise RailError.
"""
import re
from collections import deque
from datetime import timedelta
from threading import Condition, Event, Lock, Thread
from time import perf_counter

import serial

from telemetry import utc

TRAVEL_STEPS = {"A": 20466, "B": 21447}
STEP_MM = 70/1600
BACKOFF = 115*STEP_MM
HOME_APPROACH_MM = 20


def nearest(axis, position, span=None):
    return "HIGH" if 2*position > (span or TRAVEL_STEPS[axis]*STEP_MM) else "LOW"


def home_position(axis, side, span=None):
    nominal = TRAVEL_STEPS[axis]*STEP_MM
    return min(span or nominal, nominal)-BACKOFF if side == "HIGH" else BACKOFF


STATUS = re.compile(r"BENCH(\d) (\d+) (IDLE|BUSY) (\?|-?\d+\.\d+) ([01]{2}) (\?|-?\d+\.\d+) ([01]{2})")
MARK = re.compile(r"T (OUT|DWELL|RETURN|PARK) (\d+)")
TOLERANCE = .045  # mm, one step is 0.04375 mm
PING, STALE, BOOT = .35, 1.2, 1.8


class RailError(RuntimeError):
    pass


def wall(moment, anchor=None):
    """Host UTC of a perf_counter instant. Pass one anchor, (utc(), perf_counter()),
    for several instants so their spacing keeps perf_counter precision; the wall
    clock itself only ticks every 15.6 ms on Windows."""
    stamp, reference = anchor or (utc(), perf_counter())
    return stamp - timedelta(seconds=reference-moment)


class Rails:
    def __init__(self, port, log_path, abort=None, factory=serial.Serial):
        self.port, self.log_path, self.factory = port, log_path, factory
        self.abort = abort or Event()
        self.lock = Lock()
        self.write_lock = Lock()
        self.log_lock = Lock()
        self.changed = Condition(self.lock)
        self.link = self.file = self.thread = None
        self.status = None
        self.statuses = 0
        self.error = None
        self.closing = False
        self.aborted = False
        self.spans = {}
        self.clock = deque()
        self.reset()

    def reset(self):
        self.done_at = None
        self.fault = None
        self.marks = {}
        self.span_report = None

    # ---- link -------------------------------------------------------------
    def open(self, timeout=6):
        if not re.fullmatch(r"COM[1-9]\d*", self.port):
            raise RailError("Expected a Windows COM port")
        self.file = open(self.log_path, "x", encoding="utf8")
        self.record("Opened "+self.port)
        try:
            self.link = self.factory(self.port, 115200, timeout=.02, write_timeout=.5)
        except (OSError, ValueError, serial.SerialException) as exc:
            self.close()
            raise RailError(str(exc)) from exc
        self.opened = perf_counter()
        self.thread = Thread(target=self.run, name="rails", daemon=True)
        self.thread.start()
        with self.changed:
            self.changed.wait_for(lambda: self.status or self.error, timeout)
        if self.error or not self.status:
            self.close()
            raise RailError(self.error or "No status from the rail controller")
        if self.status["version"] != "6":
            self.close()
            raise RailError(f"Found BENCH{self.status['version']}. Upload firmware/InertBench (BENCH6)")

    def close(self):
        self.closing = True
        if self.thread:
            self.thread.join(2)
        if self.link:
            try:
                if (self.abort.is_set() and not self.aborted) or (self.status and not self.status["idle"]):
                    self.aborted = True
                    self.write("X")
            except (OSError, serial.SerialException):
                pass
            self.link.close()
        if self.file:
            self.record("Closed")
            with self.log_lock:
                self.file.close()
                self.file = None
        self.link = None

    def record(self, text):
        with self.log_lock:
            if self.file:
                print(utc().isoformat(), text, file=self.file, flush=True)

    def write(self, text):
        with self.write_lock:
            self.link.write((text+"\n").encode())
        if text != "S":
            self.record("> "+text)

    def fail(self, reason):
        with self.changed:
            if not self.error:
                self.error = reason
                self.record("Link failed · "+reason)
            self.changed.notify_all()

    def run(self):
        buffer = b""
        ping = self.opened + BOOT  # let the bootloader finish before sending
        while not self.closing:
            try:
                now = perf_counter()
                if self.status and ping > now + PING:
                    ping = now  # the board has booted and reported: start the heartbeat
                if self.abort.is_set() and not self.aborted:
                    self.aborted = True
                    self.write("X")
                if now >= ping:
                    self.write("S")
                    ping = now + PING
                buffer += self.link.read(256)
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    self.line(line.decode("ascii", errors="replace").strip(), perf_counter())
                if len(buffer) > 2048:
                    raise RailError("Invalid data")
                last = self.last_status if self.status else self.opened + 6
                if perf_counter() - last > (STALE if self.status else 0):
                    raise RailError("No valid status")
            except (OSError, serial.SerialException, RailError) as exc:
                self.fail(str(exc))
                return

    def line(self, text, now):
        self.record(text)
        with self.changed:
            match = STATUS.fullmatch(text)
            if match:
                version, board, state, a, la, b, lb = match.groups()
                if self.status and self.status["version"] != version:
                    raise RailError("Firmware changed")
                self.status = dict(version=version, board_ms=int(board), idle=state == "IDLE",
                                   A=None if a == "?" else float(a),
                                   B=None if b == "?" else float(b), limits=la+lb)
                self.last_status = now
                self.statuses += 1
                self.sync(now, int(board))
            elif text.startswith("SPAN "):
                self.span_report = re.fullmatch(r"SPAN ([AB]) (\d{1,6})", text)
            elif text == "DONE":
                self.done_at = self.statuses
            elif text.startswith(("FAULT", "ERR")):
                self.fault = text
            else:
                match = MARK.fullmatch(text)
                if match:
                    self.marks[match[1]] = int(match[2])
                    self.sync(now, int(match[2]))
            self.changed.notify_all()

    # ---- clock ------------------------------------------------------------
    def sync(self, now, board_ms):
        """Lower envelope of host-minus-board time over the last 30 s. Serial
        delay only ever adds, so the minimum is the best estimate."""
        self.clock.append((now, now - board_ms/1000))
        while self.clock[0][0] < now - 30:
            self.clock.popleft()

    def host_time(self, board_ms):
        with self.lock:
            return board_ms/1000 + min(offset for _, offset in self.clock)

    # ---- commands ---------------------------------------------------------
    def snapshot(self):
        with self.lock:
            return dict(self.status) if self.status else None

    def check(self):
        if self.abort.is_set():
            raise RailError("Aborted")
        if self.error:
            raise RailError(self.error)

    def command(self, text, timeout):
        with self.changed:
            self.check()
            # The previous command returned only after its post-DONE IDLE status,
            # so a current IDLE status cannot belong to an earlier operation.
            if not self.changed.wait_for(lambda: self.error or self.abort.is_set() or
                                         self.status["idle"], 2):
                raise RailError("Controller busy")
            self.check()
            if self.status["limits"] != "0000":
                raise RailError(f"Limit switch active ({self.status['limits']})")
            self.reset()
            self.write(text)
            deadline = perf_counter() + timeout
            while True:
                self.changed.wait(.05)
                self.check()
                if self.fault:
                    raise RailError(f"{text}: {self.fault}")
                if (self.done_at is not None and self.statuses > self.done_at
                        and self.status["idle"]):
                    return dict(self.marks)
                if perf_counter() > deadline:
                    self.write("X")
                    raise RailError(f"{text}: no completion after {timeout:.0f} s")

    def verify(self, axis, target):
        actual = self.snapshot()[axis]
        if actual is None or abs(actual-target) > TOLERANCE:
            raise RailError(f"{axis} reports {actual} mm, expected {target:.3f} mm")
        return actual

    def calibrate(self, axis, first):
        side = nearest(axis, first)
        self.spans.pop(axis, None)
        self.command("M"+axis+side[0], 265)
        report = self.span_report
        if not report or report[1] != axis or abs(int(report[2])-TRAVEL_STEPS[axis]) > 22:
            raise RailError(axis+" missing or invalid switch span")
        span = int(report[2])*STEP_MM
        self.verify(axis, home_position(axis, side, span))
        self.spans[axis] = span
        return span

    def rehome(self, axis, speed):
        position = self.snapshot()[axis]
        span = self.spans.get(axis)
        if position is None or not span:
            raise RailError(axis+" needs a measured span and known position")
        side = nearest(axis, position, span)
        approach = span-HOME_APPROACH_MM if side == "HIGH" else HOME_APPROACH_MM
        if min(position, span-position) > HOME_APPROACH_MM:
            self.move(axis, approach, speed)
        self.command("Q"+axis, 15)
        self.verify(axis, home_position(axis, side, span))
        return side

    def home(self, axis):
        self.command("H"+axis, 265)
        if self.snapshot()[axis] is None:
            raise RailError(axis+" position unknown after homing")

    def move(self, axis, target, speed):
        current = self.snapshot()[axis]
        if current is None:
            raise RailError("Home "+axis+" first")
        if abs(current-target) > TOLERANCE/2:
            self.command(f"{axis} {target:.3f} {speed:g}", abs(target-current)/speed*1.5 + 5)
        return self.verify(axis, target)

    def profile(self, axis, dwell, park, speed, accel, hold_ms):
        """Runs park → dwell → hold → park on the board. Returns each edge as a
        host monotonic instant."""
        self.verify(axis, park)
        travel = abs(dwell-park)
        timeout = 2*(travel/speed + speed/accel) + hold_ms/1000 + 5
        marks = self.command(f"P{axis} {dwell:.3f} {park:.3f} {speed:g} {accel:g} {hold_ms:g}", timeout)
        if set(marks) != {"OUT", "DWELL", "RETURN", "PARK"}:
            raise RailError("Profile edges missing: "+", ".join(sorted(marks)))
        self.verify(axis, park)
        return {edge: self.host_time(ms) for edge, ms in marks.items()}
