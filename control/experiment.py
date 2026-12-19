"""Blocking sequencing engine. Run on a worker thread, independently of Qt."""
import csv
import json
import re
from dataclasses import asdict, dataclass
from pathlib import Path
from threading import Event
from time import monotonic
from uuid import uuid4

from telemetry import historical, inspect_row, synthetic, timestamp, utc
from profiles import position

REPLAY_STEP = .05


@dataclass(frozen=True)
class Config:
    name: str
    detector: str
    seconds: float
    repetitions: int
    replay: str = ""
    fault: bool = False
    preview: dict | None = None


class SimulatedLogger:
    def start(self):
        self.origin = monotonic()

    def stop(self):
        pass


class Cancelled(Exception):
    pass


class Experiment:
    def __init__(self, config, motion, root, notify=lambda **kwargs: None, logger=None):
        self.cfg, self.motion, self.notify = config, motion, notify
        self.logger = logger or SimulatedLogger()
        self.abort, self.stop = Event(), Event()
        slug = re.sub(r"[^A-Za-z0-9_-]+", "_", config.name)[:48]
        self.folder = Path(root) / f"{utc():%Y%m%dT%H%M%SZ}_{slug}_{uuid4().hex[:8]}"
        self.current = 0

    def event(self, message):
        record = dict(utc=utc().isoformat(), run=self.current, message=message)
        with (self.folder / "events.jsonl").open("a", encoding="utf8") as stream:
            print(json.dumps(record), file=stream)
        self.notify(message=message, run=self.current)

    def check(self, delay=0):
        if self.abort.wait(delay):
            raise Cancelled("Aborted")
        if self.stop.is_set():
            raise Cancelled("Stopped")

    def move(self, target):
        self.event("Moving to "+target)
        self.motion.command(target)
        deadline = monotonic() + 5
        while not self.motion.acknowledged():
            if monotonic() > deadline:
                raise TimeoutError("Motion acknowledgement timed out")
            self.check(.025)
        self.event("Acknowledged "+target)

    def samples(self):
        start = monotonic()
        if self.cfg.replay:
            first = None
            while True:
                self.check(REPLAY_STEP)
                row = next(self.rows, None)
                if row is None:
                    raise EOFError("Replay ended before requested duration")
                try:
                    stamp = timestamp(row)
                except (ValueError, OverflowError):
                    yield row, utc(), 0
                    raise ValueError("Invalid replay timestamp")
                first = first or stamp
                elapsed = (stamp - first).total_seconds()
                yield row, stamp, elapsed
                if elapsed >= self.cfg.seconds:
                    return
        else:
            while True:
                self.check()
                elapsed = monotonic() - start
                row = synthetic(self.cfg.detector, monotonic() - self.origin)
                yield row, utc(), elapsed
                if elapsed >= self.cfg.seconds:
                    return
                self.check(min(.25, self.cfg.seconds - elapsed))

    def run_once(self, summary):
        result = dict(run=self.current, detector=self.cfg.detector, status="Failed",
                      started_utc=utc().isoformat(), ended_utc="", first_rx="", last_rx="",
                      elapsed_s="", delta_d1="", unit1="", delta_d2="", unit2="", flags="")
        flags, blocked, baseline, previous = set(), set(), {}, {}
        last_stamp = None
        if self.cfg.preview:
            result["b_mm"] = ""
        try:
            self.check()
            plan = self.cfg.preview
            marks = []
            if plan:
                b = plan["positions"][(self.current-1)//plan["repeats"]]
                result["b_mm"] = b
                if (self.current-1) % plan["repeats"] == 0:
                    self.event(f"Virtual B set to {b:.3f} mm")
                p = plan["profile"]
                marks = sorted([(q["start_us"], q["phase"]) for q in p["phases"]] +
                               [(p["gate_start_us"], "gate open"), (p["gate_end_us"], "gate close"),
                                (p["cycle_end_us"], "parked")])
                if self.cfg.fault:
                    raise RuntimeError("Simulated rail fault")
            else:
                self.move("run")
            self.event("Acquiring")
            path = self.folder / f"run_{self.current:03}.csv"
            with path.open("w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.writer(stream)
                keys = "d1 u1d r1 u1r d2 u2d r2 u2r".split()
                extra = ["model_a_mm", "model_b_mm", "model_gate"] if plan else []
                writer.writerow(["recorded_utc", "elapsed_s", "sn", "rx", *keys, "flags", "raw_json", *extra])
                for row, now, elapsed in self.samples():
                    while marks and marks[0][0] <= elapsed*1e6 + .001:
                        us, label = marks.pop(0)
                        self.event(f"Virtual {label} at model +{us/1e6:.6f} s")
                    values, issues = inspect_row(row, now)
                    fatal = None
                    if row.get("sn") != self.cfg.detector:
                        fatal = "Detector identity mismatch"
                    if "invalid timestamp" in issues:
                        fatal = "Invalid timestamp"
                    elif last_stamp:
                        gap = (now - last_stamp).total_seconds()
                        if gap < 0:
                            fatal = "Timestamp moved backwards"
                        elif gap == 0:
                            issues.append("duplicate timestamp")
                            blocked.update(("1", "2"))
                        elif gap > 5:
                            issues.append("stale gap")
                            blocked.update(("1", "2"))
                    else:
                        baseline = values
                        result["first_rx"] = now.isoformat()
                    if fatal:
                        issues.append(fatal)
                    for i in "12":
                        key = "d"+i
                        if key not in values:
                            blocked.add(i)
                        elif key in previous:
                            number, unit = values[key]
                            old, prior_unit = previous[key]
                            if unit != prior_unit or number < old:
                                issues.append(key+(" unit changed" if unit != prior_unit else " decreased"))
                                blocked.add(i)
                    flags.update(issues)
                    rx = "" if "invalid timestamp" in issues else now.isoformat()
                    trace = []
                    if plan:
                        trace = [round(position(plan,elapsed),4), b,
                                 int(p["gate_start_us"] <= elapsed*1e6 < p["gate_end_us"])]
                    writer.writerow([utc().isoformat(), elapsed, row.get("sn"), rx,
                                     *(row.get(k) for k in keys), " | ".join(issues), json.dumps(row), *trace])
                    stream.flush()
                    self.notify(row=row, issues=issues, elapsed=elapsed, run=self.current)
                    if fatal:
                        raise ValueError(fatal)
                    previous, last_stamp = values, now
                    result.update(last_rx=now.isoformat(), elapsed_s=elapsed)
            self.check()
            if not plan:
                self.move("home")
            self.check()
            for i in "12":
                key = "d"+i
                if i not in blocked:
                    result["delta_"+key] = str(previous[key][0] - baseline[key][0])
                    result["unit"+i] = previous[key][1]
            result["status"] = "Flagged" if flags else "Complete"
            self.event(f"Run {self.current} • {result['status']} • " + " / ".join(
                f"{result['delta_d'+i]} {result['unit'+i]}" if result["unit"+i] else "—"
                for i in "12"))
            return bool(flags)
        except Cancelled as exc:
            result["status"] = str(exc)
            raise
        except Exception as exc:
            flags.add(str(exc))
            raise
        finally:
            result.update(ended_utc=utc().isoformat(), flags=" | ".join(sorted(flags)))
            writer = csv.DictWriter(summary, fieldnames=result)
            if self.current == 1:
                writer.writeheader()
            writer.writerow(result)
            summary.flush()

    def execute(self):
        cfg = self.cfg
        if not cfg.name.strip() or not cfg.detector or not 0 < cfg.seconds <= 86400 or not 1 <= cfg.repetitions <= 10000:
            raise ValueError("Invalid experiment configuration")
        self.folder.mkdir(parents=True)
        (self.folder / "config.json").write_text(json.dumps(asdict(cfg), indent=2), encoding="utf8")
        self.rows = historical(cfg.replay)
        started = flagged = False
        status = "Complete"
        try:
            self.check()
            self.logger.start()
            started = True
            self.origin = monotonic()
            self.event("Session logging started")
            if cfg.preview:
                self.event(f"Virtual A start {cfg.preview['start']:.3f} mm → park {cfg.preview['park']:.3f} mm")
            else:
                self.move("home")
            with (self.folder / "summary.csv").open("w", newline="", encoding="utf-8-sig") as summary:
                for self.current in range(1, cfg.repetitions + 1):
                    flagged |= self.run_once(summary)
            if flagged:
                status = "Complete with flags"
        except Cancelled as exc:
            status = str(exc)
        except Exception as exc:
            status = f"Failed • {exc}"
        finally:
            try:
                if not status.startswith("Complete"):
                    self.motion.halt()
                    if status == "Stopped" and not cfg.preview:
                        self.stop.clear()
                        self.move("home")
            except Exception as exc:
                self.motion.halt()
                status = f"Return interrupted • {exc}"
            finally:
                self.rows.close()
                if started:
                    try:
                        self.logger.stop()
                        self.event("Session logging stopped")
                    except Exception as exc:
                        status += f" • Logging stop failed: {exc}"
            self.event(status)
        return status
