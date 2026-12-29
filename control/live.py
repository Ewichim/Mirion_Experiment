"""Live session: the rails run the planned profiles while every Mirion reading
is captured, then each trial's scoring window is reduced to a dose delta.

Procedure
  1. Validate the plan, period and profile limits. Write config.json, plan.csv.
  2. Capture detector readings (detector.csv) and require a fresh one.
  3. Optionally start the Mirion Data Logger's own session files.
  4. Connect BENCH6, measure A then B, move B to the first distance, A to park.
  5. Each trial: reposition outside scoring windows, start the profile at its
     scheduled time (the board times park → dwell → hold → park), record the
     board-timed edges.
  6. Each scoring window starts at OUT and lasts the configured period minus
     one second. Wait for a closing reading, then allow the next movement.
Stop finishes the current trial and leaves A at park. Abort sends X at once:
positions become unknown and nothing returns automatically.
"""
import csv
import json
import re
from dataclasses import asdict, dataclass
from decimal import Decimal
from math import ceil
from pathlib import Path
from threading import Event, Lock, Thread
from time import perf_counter, sleep
from uuid import uuid4

import serial

from profiles import (A_POSITION_SPEED, B_RUN_SPEED, COMMAND_OVERHEAD, PROFILE_MAX_ACCEL,
                      PROFILE_MAX_SPEED, check_profile_limits, live_minimum_period,
                      WINDOW_GUARD, sweep_schedule)
from rails import Rails, nearest, wall
from telemetry import Mirion, inspect_row, timestamp, utc
from trial_exports import FIELDS as SUMMARY, TrialExports, window_samples

KEYS = "d1 u1d r1 u1r d2 u2d r2 u2r".split()
FRESH = 15     # s, newest reading must be this recent to start
SILENCE = 30   # s without a new reading stops the session
LATE = 30      # s to wait for the reading that closes a window
GAP = 10       # s between readings inside a window before it is flagged
TIMING = .05   # s of edge deviation from the model before it is flagged
REHOME_INTERVAL = 10

@dataclass(frozen=True)
class LiveConfig:
    name: str
    detector: str      # "serial / interface", as the Mirion backend lists it
    port: str
    period: float      # start-to-start seconds
    models: tuple      # plan() models from Profile & references; ten for a sweep
    mirion_logging: bool = True
    rehearsal: bool = False
    rehome_a: bool = False
    external: bool = False   # detector not connected to the PC (e.g. a logging Ludlum 9DP*)


EXTERNAL = "External detector · not connected"
MANEUVER_FIELDS = ["utc", "local_time", "trial", "action", "axis", "target_mm",
                   "a_mm", "b_mm", "pulse_ms", "detail"]


def rehome_plan(schedule):
    """Map upcoming trial indices to the reason for re-zeroing A."""
    stops = {}
    last_home = 0
    for index in range(1, len(schedule)):
        changed = schedule[index][1] != schedule[index-1][1]
        if changed or index-last_home >= REHOME_INTERVAL:
            stops[index] = "B position change" if changed else f"{REHOME_INTERVAL} trials"
            last_home = index
    return stops


class Cancelled(Exception):
    pass


def detector_key(row):
    return f"{row.get('sn')} / {row.get('iface', '')}"


def boundary_doses(first, last):
    """Keep valid cumulative boundary readings in their common native units."""
    result = {}
    if first:
        result["baseline_rx"] = first[0].isoformat()
    if last:
        result["end_rx"] = last[0].isoformat()
    for i in "12":
        key = "d"+i
        values = {name: row[1][key] for name, row in (("start", first), ("end", last))
                  if row and key in row[1]}
        units = {unit for _, unit in values.values()}
        if len(units) == 1:
            result["unit"+i] = units.pop()
            for name, (number, _) in values.items():
                result[name+"_"+key] = str(number)
    return result


def integrate_rate(samples, channel, result, flags):
    """Trapezoidal estimate over the same sampled interval as the dose delta."""
    key = "r"+channel
    rates = [values.get(key) for _, values, _ in samples]
    if not any(rates):
        return
    if not all(rates):
        flags.append(key+" incomplete")
        return
    units = {unit for _, unit in rates}
    if len(units) != 1:
        flags.append(key+" unit changed")
        return
    unit = units.pop()
    match = re.fullmatch(r"([pnuµμmk]?(?:Sv|rem)(?:\([^)]*\))?)/(h|min|s)(\([^)]*\))?", unit)
    if not match:
        return  # count and contamination rates are not dose rates
    dose_unit = match[1] + (match[3] or "")
    if result.get("unit"+channel, dose_unit) != dose_unit:
        flags.append(key+" dose unit mismatch")
        return
    divisor = {"h": 3600, "min": 60, "s": 1}[match[2]]
    total = Decimal(0)
    for (a, _, _), (b, _, _), r0, r1 in zip(samples, samples[1:], rates, rates[1:]):
        seconds = (b-a).total_seconds()
        if not 0 < seconds <= GAP:
            return
        total += (r0[0]+r1[0])*Decimal(str(seconds))/(2*divisor)
    if len(samples) >= 2:
        result["integrated_d"+channel] = format(total, ".12g")
        result["unit"+channel] = dose_unit


def reduce(rows, start, end):
    """Dose delta across [start, end] from cumulative readings.

    rows: time-ordered (stamp, values, issues) from inspect_row. Uses the last
    reading at or before start and the first at or after end. Rate integration
    uses those same timestamps. Returns None until the closing reading arrives."""
    first, last, inside = window_samples(rows, start, end)
    if not last:
        return None
    result, flags = boundary_doses(first, last), []
    result["readings"] = len(inside)
    if not first:
        return dict(result, flags=["no reading before window"])
    result["effective_window_s"] = round((last[0]-first[0]).total_seconds(), 3)
    for a, b in zip(inside, inside[1:]):
        gap = (b[0]-a[0]).total_seconds()
        if gap > GAP:
            flags.append(f"reading gap {gap:.1f} s")
    # A channel counts as reported when its dose appears in the window. Issues
    # about a channel the detector does not have (RDS-32 channel 2) are ignored;
    # a reported channel that drops out is flagged as incomplete below.
    reported = {i for i in "12" if any("d"+i in r[1] for r in inside)}
    for stamp, values, issues in inside:
        flags.extend(x for x in issues if not x.endswith(" missing") and
                     not (x[:1] in "dr" and x[1:2] in "12" and x[1] not in reported))
    for i in "12":
        key = "d"+i
        present = [key in r[1] for r in inside]
        if not any(present):
            continue  # channel not reported by this detector
        if not all(present):
            flags.append(key+" incomplete")
            continue
        units = {r[1][key][1] for r in inside}
        series = [r[1][key][0] for r in inside]
        if len(units) > 1:
            flags.append(key+" unit changed")
        elif any(b < a for a, b in zip(series, series[1:])):
            flags.append(key+" decreased")
        else:
            result["delta_"+key] = str(series[-1]-series[0])
            result["unit"+i] = units.pop()
    for i in "12":
        integrate_rate(inside, i, result, flags)
    result["flags"] = sorted(set(flags), key=flags.index)
    return result


class Detector:
    """Polls the Mirion snapshot and keeps every new reading of every detector."""
    def __init__(self, api, key, path, context, interval=.5):
        self.api, self.key, self.context, self.interval = api, key, context, interval
        self.rows = []
        self.raw_rows = None
        self.lock = Lock()
        self.halt = Event()
        self.seen = {}
        self.logging_active = None
        self.error = None
        self.last_new = None
        self.stream = path.open("x", newline="", encoding="utf-8-sig")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(["host_utc", "rx", "detector", *KEYS, "issues",
                              "a_mm", "b_mm", "rails", "trial", "raw_json"])
        self.thread = Thread(target=self.run, name="detector", daemon=True)

    def run(self):
        while True:
            try:
                snapshot = self.api.get("snapshot")
                self.logging_active = snapshot.get("logging_active")
                for row in snapshot.get("display_payloads", []):
                    if isinstance(row, dict) and row.get("sn"):
                        self.add(row)
                self.error = None
            except Exception as exc:
                self.error = str(exc)[:160]
            if self.halt.wait(self.interval):
                return

    def add(self, row):
        key = detector_key(row)
        raw = row.get("ts_rx_iso") or row.get("rx_iso") or row.get("time")
        if self.seen.get(key) == raw:
            return
        self.seen[key] = raw
        try:
            stamp = timestamp(row)
        except (ValueError, TypeError, OverflowError):
            stamp = None
        values, issues = inspect_row(row, stamp or utc())
        context = self.context()
        self.writer.writerow([utc().isoformat(), raw, key, *(row.get(k) for k in KEYS),
                              " | ".join(issues), *context, json.dumps(row, ensure_ascii=False)])
        self.stream.flush()
        if key == self.key and stamp:
            with self.lock:
                if not self.rows or stamp > self.rows[-1][0]:
                    self.rows.append((stamp, values, issues))
                    if self.raw_rows is not None:
                        self.raw_rows.append(row)
                    self.last_new = perf_counter()

    def latest(self):
        with self.lock:
            return list(self.rows)

    def close(self):
        self.halt.set()
        self.thread.join(5)
        self.stream.close()


class LiveSession:
    def __init__(self, config, root, notify=lambda **data: None, api=None,
                 factory=serial.Serial):
        self.cfg, self.notify, self.factory = config, notify, factory
        self.api = api or Mirion()
        self.detector_api = api or Mirion()
        self.abort, self.stop = Event(), Event()
        slug = re.sub(r"[^A-Za-z0-9_-]+", "_", config.name)[:48]
        kind = getattr(config, "kind", "live")
        if config.rehearsal:
            kind = "rehearsal" if kind == "live" else kind+"_rehearsal"
        self.folder = Path(root) / f"{utc():%Y%m%dT%H%M%SZ}_{slug}_{kind}_{uuid4().hex[:8]}"
        self.rails = self.detector = self.summary = self.exports = None
        self.trial = None
        self.pending = []
        self.written = 0
        self.flagged = False
        self.window_end = 0
        self.poll = .5  # s between Mirion snapshots; readings arrive every 2–8 s

    # ---- records ----------------------------------------------------------
    def event(self, message, **extra):
        record = dict(utc=utc().isoformat(), trial=self.trial, message=message, **extra)
        with (self.folder/"events.jsonl").open("a", encoding="utf8") as stream:
            print(json.dumps(record, ensure_ascii=False), file=stream)
        self.notify(message=message)

    def maneuver(self, action, axis="", target=None, at=None, a=None, b=None, pulse_ms="", detail=""):
        """One row per rail maneuver in maneuvers.csv, for matching an external detector's log."""
        at = at or utc()
        state = self.rails.snapshot() if self.rails else None
        if state:
            a = state["A"] if a is None else a
            b = state["B"] if b is None else b
        path = self.folder/"maneuvers.csv"
        new = not path.exists()
        with path.open("a", newline="", encoding="utf-8-sig") as stream:
            writer = csv.writer(stream)
            if new:
                writer.writerow(MANEUVER_FIELDS)
            mm = lambda v: "" if v is None else f"{v:.3f}"
            writer.writerow([at.isoformat(), at.astimezone().isoformat(), self.trial or "", action, axis,
                             mm(target), mm(a), mm(b), pulse_ms, detail])

    def move(self, axis, target, speed, detail=""):
        self.maneuver("move_start", axis, target, detail=detail)
        self.rails.move(axis, target, speed)
        self.maneuver("move_end", axis, target, detail=detail)

    def context(self):
        state = self.rails.snapshot() if self.rails else None
        if not state:
            return "", "", "", self.trial or ""
        return (state["A"], state["B"], ("IDLE" if state["idle"] else "BUSY")+" "+state["limits"],
                self.trial or "")

    def progress(self, text):
        self.notify(session=text, fraction=self.written/len(self.schedule))

    # ---- checks -----------------------------------------------------------
    def validate(self):
        cfg = self.cfg
        if not cfg.name.strip() or not (cfg.detector or cfg.external) or not cfg.models:
            raise ValueError("Choose a detector and a valid profile plan")
        for model in cfg.models:
            check_profile_limits(model["profile"])
        minimum = live_minimum_period(list(cfg.models))
        if cfg.period < minimum:
            raise ValueError(f"Live sessions need a start interval of at least {minimum:.2f} s "
                             "to complete the motion and leave time before the next cycle")
        schedule = sweep_schedule(list(cfg.models), cfg.period, minimum=minimum)
        return schedule, minimum

    def checkpoint(self, stop=False):
        if self.abort.is_set():
            raise Cancelled("Aborted")
        if stop and self.stop.is_set():
            raise Cancelled("Stopped")
        if self.rails:
            self.rails.check()
        last = self.detector.last_new if self.detector else None
        if last is not None and perf_counter()-last > SILENCE:
            raise RuntimeError(f"No reading from {self.cfg.detector} for {SILENCE} s"
                               + (f" · {self.detector.error}" if self.detector.error else ""))

    def wait_until(self, moment, stop=True):
        while True:
            self.checkpoint(stop)
            remaining = moment - perf_counter()
            if remaining <= 0:
                return
            if remaining > .03:
                self.resolve()
                self.abort.wait(min(remaining-.02, .05))  # Windows waits overrun by up to 16 ms
            else:
                sleep(0)

    # ---- procedure --------------------------------------------------------
    def execute(self):
        cfg = self.cfg
        self.schedule, minimum = self.validate()
        homes = rehome_plan(self.schedule) if cfg.rehome_a else {}
        self.folder.mkdir(parents=True)
        config = asdict(cfg)
        config.update(minimum_period_s=minimum, trials=len(self.schedule),
                      repeats_by_pulse_ms={str(m["profile"]["pulse_ms"]): m["repeats"] for m in cfg.models},
                      repeats="repeats_by_pulse_ms: trials of each pulse length at every B distance. "
                              "plan.csv lists each trial with its repeat number and planned repeats.",
                      measurement_window="Starts at actual A OUT. Nominal duration is period minus "
                      "window_guard_s. A late return extends the window. Wait for the closing "
                      "detector sample and the guard before any subsequent motion, then reposition "
                      "or re-home if needed. Final trial uses the same duration.",
                      window_guard_s=WINDOW_GUARD,
                      integrated_dose="Trapezoidal integration of reported dose rates over baseline_rx "
                      "through end_rx, in the same native dose units as the cumulative difference.",
                      firmware_limits=dict(speed_mm_s=PROFILE_MAX_SPEED, accel_mm_s2=PROFILE_MAX_ACCEL),
                      a_position_speed_mm_s=A_POSITION_SPEED, b_run_speed_mm_s=B_RUN_SPEED,
                      clock="All times are host UTC. Board edges are mapped through the lower "
                            "envelope of serial arrival times. Mirion rx is the backend's arrival time.",
                      maneuvers="maneuvers.csv: every rail maneuver with host UTC and local time. "
                                "OUT/DWELL/RETURN/PARK rows are board-timed profile edges; A is at "
                                "the centerline between DWELL and RETURN.")
        if cfg.external:
            config.update(mirion_logging=False,
                          external_detector="Not connected. No readings or doses are recorded. "
                          "Match the detector's own log to maneuvers.csv and the summary windows "
                          "using its clock offset from this PC.")
        (self.folder/"config.json").write_text(json.dumps(config, indent=2), encoding="utf8")
        with (self.folder/"plan.csv").open("x", newline="", encoding="utf-8-sig") as out:
            writer = csv.writer(out)
            writer.writerow(["trial", "planned_start_s", "study", "pulse_ms", "b_mm", "repeat",
                             "a_park_mm", "a_center_mm", "rehome_a_before", "planned_repeats"])
            for number, (start, b, repeat, m) in enumerate(self.schedule, 1):
                p = m["profile"]
                writer.writerow([number, start, p["study"], p["pulse_ms"], b, repeat,
                                 m["park"], m["center"], homes.get(number-1, ""), m["repeats"]])
        status = "Complete"
        owned = False
        try:
            self.summary = (self.folder/"summary.csv").open("x", newline="", encoding="utf-8-sig")
            self.summary_writer = csv.DictWriter(self.summary, SUMMARY)
            self.summary_writer.writeheader()
            self.exports = TrialExports(self.folder, cfg.models[0]["reference"])
            self.event(("Rehearsal" if cfg.rehearsal else "Live session")
                       + f" · {len(self.schedule)} trials every {cfg.period:g} s"
                       + (" · external detector, timestamps only" if cfg.external else ""))
            if not cfg.external:
                self.detector = Detector(self.detector_api, cfg.detector, self.folder/"detector.csv",
                                         self.context, self.poll)
                self.detector.thread.start()
            self.await_reading()
            if cfg.mirion_logging and not cfg.external:
                owned = self.api.logging("start")
                self.event("Mirion Data Logger session " + ("started" if owned else "already running · left as is"))
            self.rails = Rails(cfg.port, self.folder/"rails.log", self.abort, self.factory)
            self.rails.open()
            _, b, _, model = self.schedule[0]
            self.calibrate(model["park"], b,
                           ((m["park"], m["center"], pos) for _, pos, _, m in self.schedule))
            self.reposition(b, model["park"])
            self.await_reading(after=utc())
            planned = perf_counter() + COMMAND_OVERHEAD
            for index, (_, b, repeat, model) in enumerate(self.schedule):
                if index:
                    self.wait_until(planned)
                    self.trial = None
                    if index in homes:
                        self.rehome_between_trials(b, model["park"], homes[index])
                        planned = perf_counter()+COMMAND_OVERHEAD
                    elif self.reposition(b, model["park"]):
                        self.await_reading(after=utc())
                        planned = perf_counter()+COMMAND_OVERHEAD
                self.run_trial(index, planned, b, repeat, model)
                self.finish_window()
                # Base the next start on the actual closing sample/processing time.
                # Even if data is late, no later movement can enter the prior window.
                planned = max(self.window_end, perf_counter()) + WINDOW_GUARD
            self.trial = None
            self.event("All trials run · A parked · waiting for the last readings")
            self.resolve(final=True, wait=True)
            if self.flagged:
                status = "Complete with flags"
        except Cancelled as exc:
            status = str(exc)
        except Exception as exc:
            status = f"Failed • {exc}"
        finally:
            if self.abort.is_set():
                status = "Aborted"
            if status == "Stopped":
                self.trial = None
                self.resolve(final=True, wait=True)
                status = "Stopped · " + self.whereabouts()
            elif status == "Aborted":
                status = ("Aborted · X sent · positions unknown · no automatic return" if self.rails
                          else "Aborted before the rails were connected")
            try:
                self.resolve(final=True)
            except Exception as exc:
                status += f" • Summary incomplete: {exc}"
            if self.rails:
                self.rails.close()
            if self.detector:
                self.detector.close()
            if owned:
                try:
                    self.api.logging("stop")
                    self.event("Mirion Data Logger session stopped")
                except Exception as exc:
                    status += f" • Mirion logging stop failed: {exc}"
            if self.summary:
                self.summary.close()
            if self.exports:
                try:
                    self.exports.finish(self.folder/"summary.csv")
                except Exception as exc:
                    status += f" • Summary formatting failed: {exc}"
                if cfg.external:  # no detector samples, so no analysis files
                    for folder in (self.exports.positions, self.exports.trials, self.exports.folder):
                        try:
                            folder.rmdir()
                        except OSError:
                            pass
            self.event(status)
        return status

    def whereabouts(self):
        state = self.rails.snapshot() if self.rails else None
        if not state:
            return "rails not connected"
        parks = {round(m["park"], 3) for m in self.cfg.models}
        return " · ".join(f"{axis} {'unknown' if state[axis] is None else format(state[axis], '.3f')+' mm'}"
                          + (" (park)" if axis == "A" and state["A"] is not None and
                             any(abs(state["A"]-p) < .0225 for p in parks) else "")
                          for axis in "AB")

    def await_reading(self, after=None):
        if self.cfg.external:
            return  # nothing to wait for; the external detector logs on its own
        deadline = perf_counter() + FRESH
        while True:
            self.checkpoint(stop=True)
            rows = self.detector.latest()
            if (rows and (utc()-rows[-1][0]).total_seconds() < FRESH
                    and (after is None or rows[-1][0] > after)):
                self.event(f"{self.cfg.detector} reporting · newest reading {rows[-1][0]:%H:%M:%S} UTC")
                return
            if perf_counter() > deadline:
                raise RuntimeError(f"No fresh reading from {self.cfg.detector}"
                                   + (f" · {self.detector.error}" if self.detector.error else ""))
            self.abort.wait(.1)

    def reposition(self, b, park):
        state = self.rails.snapshot()
        moved = False
        if state["B"] is None or abs(state["B"]-b) > .0225:
            self.event(f"B to {b:.3f} mm")
            self.move("B", b, B_RUN_SPEED, "B to next distance")
            moved = True
        if state["A"] is None or abs(state["A"]-park) > .0225:
            self.checkpoint(stop=True)
            self.event(f"A to park {park:.3f} mm")
            self.move("A", park, A_POSITION_SPEED, "A to park")
            moved = True
        return moved

    def calibrate(self, park, first_b, targets):
        for axis, first in (("A", park), ("B", first_b)):
            self.checkpoint(stop=True)
            side = nearest(axis, first)
            self.event(f"Measuring {axis} between both switches, finishing at {side}")
            self.maneuver("calibrate_start", axis, detail=f"switch to switch, finishing at {side}")
            span = self.rails.calibrate(axis, first)
            self.maneuver("calibrate_end", axis, detail=f"span {span:.3f} mm, homed at {side}")
            self.event(f"{axis} span {span:.3f} mm, homed at {side}",
                       axis=axis, span_mm=span, home_side=side)
        self.checkpoint(stop=True)
        for park, center, b in targets:
            if max(park, center) > self.rails.spans["A"]-5 or b > self.rails.spans["B"]-5:
                raise ValueError("Plan exceeds measured rail length with 5 mm margin")

    def rehome_between_trials(self, b, park, reason):
        self.checkpoint(stop=True)
        self.move("B", b, B_RUN_SPEED, "B to next distance")
        self.checkpoint(stop=True)
        self.event(f"Re-homing A · {reason}", b_mm=b, park_mm=park)
        # Treat approach, home and return as one operation for graceful Stop.
        # The serial driver still handles Abort and faults on every command.
        self.maneuver("rehome_start", "A", detail=reason)
        side = self.rails.rehome("A", A_POSITION_SPEED)
        self.maneuver("rehome_end", "A", detail=f"referenced at {side}")
        self.event(f"A referenced at {side}", home_side=side)
        self.move("A", park, A_POSITION_SPEED, "A to park")
        self.rails.verify("B", b)
        parked = utc()
        self.checkpoint(stop=True)
        self.event("A re-homed · waiting for a fresh parked reading")
        self.await_reading(after=parked)

    def finish_window(self):
        """A graceful Stop finishes the current measurement. Abort interrupts it."""
        end = self.pending[-1][2]
        self.wait_until(self.window_end, stop=False)
        if self.cfg.external:
            self.checkpoint()
            self.resolve(final=True)  # the window has ended on the session clock
            return
        while self.pending:
            self.checkpoint()
            self.resolve()
            if self.pending:
                self.abort.wait(.05)
        self.checkpoint()
        if not any(row[0] >= end for row in self.detector.latest()):
            raise RuntimeError("No closing detector reading · stopped before next movement")

    def run_trial(self, index, planned, b, repeat, model):
        p = model["profile"]
        self.trial = index+1
        self.notify(milestone=index, starts_in=planned-perf_counter(), b_mm=b, repeat=repeat)
        self.progress(f"Trial {self.trial}/{len(self.schedule)} · {p['study']} {p['pulse_ms']/1000:g} s · "
                      f"B {b:.3f} mm · repeat {repeat}/{model['repeats']} · starts {wall(planned):%H:%M:%S} UTC")
        self.wait_until(planned)
        speed = ceil(p["peak_speed_mm_s"]) + 1  # a ceiling above the peak keeps the profile triangular
        edges = self.rails.profile("A", model["center"], model["park"], min(speed, PROFILE_MAX_SPEED),
                                   p["acceleration_mm_s2"], p["hold_ms"])
        nominal_end = edges["OUT"] + self.cfg.period - WINDOW_GUARD
        self.window_end = max(nominal_end, edges["PARK"])
        state = self.rails.snapshot()
        anchor = utc(), perf_counter()
        times = {k: wall(v, anchor) for k, v in edges.items()}
        measured = dict(out_s=edges["DWELL"]-edges["OUT"], hold_s=edges["RETURN"]-edges["DWELL"],
                        back_s=edges["PARK"]-edges["RETURN"])
        model_times = dict(model_out_s=(p["dwell_start_us"])/1e6,
                           model_hold_s=(p["return_start_us"]-p["dwell_start_us"])/1e6,
                           model_back_s=(p["cycle_end_us"]-p["return_start_us"])/1e6)
        flags = [f"{name[:-2]} {1000*(measured[name]-model_times['model_'+name]):+.0f} ms vs model"
                 for name in measured if abs(measured[name]-model_times["model_"+name]) > TIMING]
        if edges["PARK"] > nominal_end:
            flags.append("motion extended measurement window")
        start, end = times["OUT"], wall(self.window_end, anchor)
        a_at = dict(OUT=model["park"], DWELL=model["center"], RETURN=model["center"], PARK=model["park"])
        for edge in ("OUT", "DWELL", "RETURN", "PARK"):
            self.maneuver(edge, "A", model["center"] if edge in ("OUT", "DWELL") else model["park"],
                          at=times[edge], a=a_at[edge], pulse_ms=p["pulse_ms"],
                          detail={"OUT": "A leaves park", "DWELL": "A reaches centerline · exposure hold starts",
                                  "RETURN": "A leaves centerline · exposure hold ends",
                                  "PARK": "A back at park"}[edge])
        self.maneuver("window_start", at=start, pulse_ms=p["pulse_ms"], detail="trial measurement window")
        self.maneuver("window_end", at=end, pulse_ms=p["pulse_ms"], detail="trial measurement window")
        record = dict(trial=self.trial, study=p["study"], pulse_ms=p["pulse_ms"], repeat=repeat,
                      planned_repeats=model["repeats"], b_mm=b, b_actual_mm=state["B"],
                      b_distance_from_ref_mm=self.exports.distance(b),
                      window_start_utc=start.isoformat(), window_end_utc=end.isoformat(),
                      flags=flags)
        self.pending.append((record, start, end))
        self.event(f"Trial {self.trial} profile complete · out {measured['out_s']:.3f} s · "
                   f"hold {measured['hold_s']:.3f} s · back {measured['back_s']:.3f} s",
                   edges_utc={k: v.isoformat() for k, v in times.items()},
                   planned_utc=wall(planned, anchor).isoformat(),
                   start_lag_ms=round(1000*(edges["OUT"]-planned), 1),
                   measured_s=measured, model_s=model_times,
                   window_start_utc=start.isoformat(), window_end_utc=end.isoformat())

    def resolve(self, final=False, wait=False):
        """Writes trial rows, in order, once their window has a closing reading."""
        give_up = perf_counter() + LATE
        while self.pending:
            record, start, end = self.pending[0]
            rows = self.detector.latest() if self.detector else []
            if self.cfg.external:
                if (utc()-end).total_seconds() < 0 and not final:
                    return
                self.pending.pop(0)
                record = dict(record, flags=" | ".join(record["flags"]))
                record["status"] = "Flagged" if record["flags"] else "Complete"
                self.flagged |= bool(record["flags"])
                self.summary_writer.writerow(record)
                self.summary.flush()
                self.written += 1
                self.progress(f"Trial {record['trial']} {record['status'].lower()} · window "
                              f"{start.astimezone():%H:%M:%S}–{end.astimezone():%H:%M:%S} local"
                              + (f" · {record['flags']}" if record["flags"] else ""))
                continue
            result = reduce(rows, start, end)
            if result is None:
                late = (utc()-end).total_seconds() > LATE
                if wait and not late and perf_counter() < give_up and not self.abort.is_set():
                    self.abort.wait(.2)
                    continue
                if not (final or late):
                    return
                first, last, samples = window_samples(rows, start, end)
                result = dict(boundary_doses(first, last), readings=len(samples),
                              flags=["no reading after window"])
            self.pending.pop(0)
            record = dict(record)
            flags = record.pop("flags") + result.pop("flags")
            record.update(result, flags=" | ".join(flags))
            record["status"] = "Flagged" if flags else "Complete"
            self.flagged |= bool(flags)
            self.summary_writer.writerow(record)
            self.summary.flush()
            self.exports.write(record, rows, start, end)
            self.written += 1
            dose = " / ".join(f"{record['delta_d'+i]} {record['unit'+i]}" for i in "12"
                              if record.get("delta_d"+i))
            self.progress(f"Trial {record['trial']} {record['status'].lower()} · {dose or 'no dose delta'}"
                          + (f" · {record['flags']}" if flags else ""))
