"""Stationary Mirion measurements. Only static sessions open the rail port."""
import csv
import json
from dataclasses import asdict, dataclass
from time import perf_counter

from live import Cancelled, Detector, EXTERNAL, GAP, KEYS, LiveSession, reduce
from profiles import A_POSITION_SPEED, B_RUN_SPEED, bounded
from rails import Rails
from telemetry import utc
from trial_exports import DOSE_FIELDS


@dataclass(frozen=True)
class MeasurementConfig:
    name: str
    detector: str
    kind: str
    seconds: float
    port: str = ""
    model: dict = None
    rehearsal: bool = False
    external: bool = False   # detector not connected to the PC; static runs only


FIELDS = ["file", "status", "detector", "a_mm", "b_mm", "start_utc", "end_utc", "readings",
          "baseline_rx", "end_rx", "effective_window_s", *DOSE_FIELDS,
          "mean_r1", "rate_unit1", "mean_r2", "rate_unit2", "flags"]


class Measurement(LiveSession):
    def execute(self):
        cfg, model = self.cfg, self.cfg.model
        if not (cfg.detector or cfg.external) or not 0 < cfg.seconds <= 86400:
            raise ValueError("Choose a detector and duration up to 24 hours")
        if cfg.external and cfg.kind != "static":
            raise ValueError("An external detector needs a static run: a background run has no motion to log")
        if cfg.kind == "static" and model and model["positions"]:
            bounded("A", model["center"])
            bounded("A", model["park"])
            targets = [bounded("B", b) for b in model["positions"]]
        elif cfg.kind == "background" and model is None:
            targets = [None]
        else:
            raise ValueError("Invalid measurement plan")
        self.folder.mkdir(parents=True)
        config = asdict(cfg)
        config["maneuvers"] = ("maneuvers.csv: every rail maneuver with host UTC and local time. "
                               "A is at the centerline from hold_start to hold_end.")
        if cfg.external:
            config["external_detector"] = ("Not connected. No readings or doses are recorded. Match the "
                                           "detector's own log to maneuvers.csv and the summary hold "
                                           "times using its clock offset from this PC.")
        (self.folder/"config.json").write_text(json.dumps(config, indent=2), encoding="utf8")
        with (self.folder/"summary.csv").open("x", newline="", encoding="utf-8-sig") as stream:
            writer = csv.DictWriter(stream, FIELDS)
            writer.writeheader()
            if not cfg.external:
                self.detector = Detector(self.detector_api, cfg.detector, self.folder/"detector.csv",
                                         self.context, self.poll)
                self.detector.raw_rows = []
                self.detector.thread.start()
            try:
                if cfg.external:
                    self.event(f"Static run · {len(targets)} positions · external detector, timestamps only")
                self.await_reading()
                if model:
                    self.rails = Rails(cfg.port, self.folder/"rails.log", self.abort, self.factory)
                    self.rails.open()
                    self.calibrate(model["park"], targets[0],
                                   ((model["park"], model["center"], b) for b in targets))
                    self.move("A", model["park"], A_POSITION_SPEED, "A to park")
                for index, b in enumerate(targets, 1):
                    self.checkpoint(stop=True)
                    if model:
                        self.event(f"Position {index}: B to {b:.3f} mm with A parked")
                        self.rails.verify("A", model["park"])
                        self.move("B", b, B_RUN_SPEED, f"B to position {index}")
                        self.await_reading()
                        self.checkpoint(stop=True)
                        self.move("A", model["center"], A_POSITION_SPEED, "A to centerline")
                    start = utc()
                    self.trial = index
                    self.maneuver("hold_start", at=start, detail=f"position {index} exposure starts")
                    complete = False
                    try:
                        self.hold(index, len(targets), b)
                        complete = True
                    finally:
                        end = utc()
                        self.maneuver("hold_end", at=end, detail=f"position {index} exposure "
                                      + ("ends" if complete else "interrupted"))
                        self.trial = None
                        try:
                            if model and not self.abort.is_set():
                                self.verify_stationary(b)
                                self.move("A", model["park"], A_POSITION_SPEED, "A to park")
                        finally:
                            self.export(writer, index, b, start, end, complete)
                            stream.flush()
                self.checkpoint(stop=True)
                status = "Complete with flags" if self.flagged else "Complete"
            except Cancelled as exc:
                status = str(exc)
            except Exception as exc:
                status = f"Failed · {exc}"
            finally:
                if self.rails:
                    self.rails.close()
                if self.detector:
                    self.detector.close()
            if self.abort.is_set():
                status = "Aborted" + (" · verify rail positions, no automatic return" if model else "")
            elif self.rails:
                status += " · "+self.rail_positions()
            self.event(status)
            return status

    def rail_positions(self):
        state = self.rails.snapshot()
        if not state or self.rails.error or self.rails.fault:
            return "Verify rail positions"
        return f"Last reported A {state['A']} mm, B {state['B']} mm"

    def verify_stationary(self, b):
        self.rails.check()
        state = self.rails.snapshot()
        if not state["idle"] or state["limits"] != "0000" or self.rails.fault:
            raise RuntimeError("Rail status changed during hold · verify positions")
        self.rails.verify("A", self.cfg.model["center"])
        self.rails.verify("B", b)

    def hold(self, index, total, b):
        seconds = self.cfg.seconds
        origin = perf_counter()
        self.notify(milestone=index-1, starts_in=0, b_mm=b)
        label = "Background" if b is None else f"Static {index}/{total} · B {b:.3f} mm"
        last = -1
        while True:
            self.checkpoint(stop=True)
            if self.rails:
                self.verify_stationary(b)
            elapsed = min(perf_counter()-origin, seconds)
            if int(elapsed) != last or elapsed >= seconds:
                self.notify(session=f"{label} · {elapsed:.0f}/{seconds:g} s",
                            fraction=(index-1+elapsed/seconds)/total)
                last = int(elapsed)
            if elapsed >= seconds:
                return
            self.stop.wait(min(.1, seconds-elapsed))

    def export(self, writer, index, b, start, end, complete):
        if self.cfg.external:
            writer.writerow(dict(status="complete" if complete else "partial", detector=EXTERNAL,
                                 a_mm=self.cfg.model["center"], b_mm=b,
                                 start_utc=start.isoformat(), end_utc=end.isoformat()))
            self.event(f"Position {index} · hold {start.astimezone():%H:%M:%S}–"
                       f"{end.astimezone():%H:%M:%S} local")
            return
        # Exclude transit and pre-session readings, including late snapshots.
        with self.detector.lock:
            samples = [(sample, raw) for sample, raw in zip(self.detector.rows, self.detector.raw_rows)
                       if start <= sample[0] <= end]
            self.detector.rows.clear()
            self.detector.raw_rows.clear()
        name = "background.csv" if b is None else f"position_{index:03d}_B_{b:.3f}mm.csv"
        a = self.cfg.model["center"] if b is not None else None
        with (self.folder/name).open("x", newline="", encoding="utf-8-sig") as out:
            data = csv.writer(out)
            data.writerow(["rx_utc", "detector", "a_mm", "b_mm", *KEYS, "issues"])
            for (stamp, _, issues), raw in samples:
                data.writerow([stamp.isoformat(), self.cfg.detector, a, b,
                               *(raw.get(k) for k in KEYS), " | ".join(issues)])
        rows = [sample for sample, _ in samples]
        result = reduce(rows, rows[0][0], rows[-1][0]) if len(rows)>1 else dict(flags=["Too few readings"])
        flags = result.pop("flags")
        if rows and max((rows[0][0]-start).total_seconds(), (end-rows[-1][0]).total_seconds()) > GAP:
            flags.append("Reading gap at measurement boundary")
        if not any("delta_d"+i in result for i in "12"):
            flags.append("No valid dose delta")
        for i in "12":
            rates = [values["r"+i] for _, values, _ in rows if "r"+i in values]
            if rates and len({unit for _, unit in rates}) == 1:
                result["mean_r"+i] = sum(v for v, _ in rates)/len(rates)
                result["rate_unit"+i] = rates[0][1]
            elif rates:
                flags.append("r"+i+" unit changed")
        self.flagged |= bool(flags)
        result.update(file=name, status="complete" if complete else "partial",
                      detector=self.cfg.detector, a_mm=a, b_mm=b, readings=len(rows),
                      start_utc=start.isoformat(), end_utc=end.isoformat(), flags=" | ".join(flags))
        writer.writerow(result)
        self.event(f"{name} · {len(rows)} readings" + (" · "+result["flags"] if flags else ""))
