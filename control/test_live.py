"""Live procedure against a simulated BENCH6 board and Mirion backend."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import csv
import json
import re
import unittest
from dataclasses import replace
from datetime import datetime, timedelta
from decimal import Decimal
from math import sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock
from time import perf_counter as monotonic, sleep
from unittest.mock import patch

import live
import profiles
from live import LiveConfig, LiveSession, reduce
from profiles import live_minimum_period, plan, read, DEFAULT
from rails import Rails, RailError
from telemetry import utc


class FakeBoard:
    """BENCH6 protocol model, advanced whenever the driver reads."""
    def __init__(self, *args, version="6", fault_on=None, **kwargs):
        self.boot = monotonic()
        self.version, self.fault_on = version, fault_on
        self.out, self.inbox = bytearray(), bytearray()
        self.pos = {"A": None, "B": None}
        self.op = None
        self.written = []
        self.lock = Lock()
        self.status()

    def ms(self, when):
        return int((when-self.boot)*1000)

    def emit(self, text):
        self.out += (text+"\n").encode()

    def status(self):
        def fmt(v):
            return "?" if v is None else f"{v:.3f}"
        self.emit(f"BENCH{self.version} {self.ms(monotonic())} {'BUSY' if self.op else 'IDLE'} "
                  f"{fmt(self.pos['A'])} 00 {fmt(self.pos['B'])} 00")

    def write(self, data):
        with self.lock:
            self.inbox += data
            while b"\n" in self.inbox:
                line, self.inbox = self.inbox.split(b"\n", 1)
                self.handle(line.decode())

    def place(self, axis, value, edge=None):
        def action(when):
            self.pos[axis] = value
            if edge:
                self.emit(f"T {edge} {self.ms(when)}")
        return action

    def mark(self, edge):
        return lambda when: self.emit(f"T {edge} {self.ms(when)}")

    def handle(self, line):
        if line != "S":
            self.written.append(line)
        now = monotonic()
        if line == "S":
            return self.status()
        if line == "X":
            self.op = None
            self.pos = {"A": None, "B": None}
            self.emit("FAULT ABORT")
            return self.status()
        if self.op:
            return self.emit("ERR unavailable")
        if line == self.fault_on:
            self.pos = {"A": None, "B": self.pos["B"]}
            self.emit("FAULT LIMIT")
            return self.status()
        if re.fullmatch(r"M[AB][LH]|Q[AB]", line):
            axis = line[1]
            steps = getattr(self, "steps", {"A":20466, "B":21447})[axis]
            if line.startswith("M"):
                if steps:
                    self.emit(f"SPAN {axis} {steps}")
                high = line.endswith("H")
            else:
                high = self.pos[axis] > steps*70/3200
            return self.start(line, [(now+.05, self.place(axis, (steps-115 if high else 115)*70/1600))])
        if line in ("HA", "HB"):
            return self.start(line, [(now+.05, self.place(line[1], 5.031))])
        move = re.fullmatch(r"([AB]) (\S+) (\S+)", line)
        if move:
            if self.pos[move[1]] is None:
                return self.emit("ERR home first")
            return self.start(line, [(now+.03, self.place(move[1], round(float(move[2])*1600/70)*70/1600))])
        profile = re.fullmatch(r"P([AB]) (\S+) (\S+) (\S+) (\S+) (\S+)", line)
        if profile:
            axis = profile[1]
            dwell, park, speed, accel, hold = map(float, profile.groups()[1:])
            if abs(self.pos[axis]-park) > .022:
                return self.emit("ERR not at park")
            leg = 2*sqrt(abs(dwell-park)/2/accel)
            self.start(line, [(now, self.mark("OUT")),
                              (now+leg, self.place(axis, dwell, "DWELL")),
                              (now+leg+hold/1000, self.mark("RETURN")),
                              (now+2*leg+hold/1000, self.place(axis, park, "PARK"))])
            return self.advance()
        self.emit("ERR syntax")

    def start(self, line, steps):
        self.emit("START "+line)
        self.op = steps
        self.status()

    def advance(self):
        now = monotonic()
        while self.op and self.op[0][0] <= now:
            when, action = self.op.pop(0)
            action(when)
            if not self.op:
                self.op = None
                self.emit("DONE")
                self.status()

    def read(self, n):
        sleep(.005)
        with self.lock:
            self.advance()
            data = bytes(self.out[:n])
            del self.out[:n]
            return data

    def close(self):
        pass


class FakeMirion:
    """One RDS-like detector: channel 1 only, a reading every 0.1 s."""
    def __init__(self):
        self.origin = monotonic()
        self.calls = []
        self.lock = Lock()

    def get(self, endpoint):
        with self.lock:
            tick = int((monotonic()-self.origin)*10)
        stamp = utc().replace(microsecond=(utc().microsecond//100000)*100000)
        row = dict(sn="202599", iface="fake", ts_rx_iso=stamp.isoformat(), record_kind="telemetry",
                   d1=round(1+tick*.001, 6), u1d="mrem", r1=.012, u1r="mrem/h",
                   d2="", u2d="µSv(N)", r2=0.0, u2r="")  # as the real RDS-32 reports
        return dict(ok=True, display_payloads=[row], logging_active=False)

    def logging(self, action):
        self.calls.append(action)
        return True


def quick_profile():
    """20 mm stroke, 0.1 s hold, 0.3 s parked either side."""
    leg = 2*sqrt(10/2000)
    us = lambda s: round(s*1e6)
    return dict(study="cs137", pulse_ms=100, park_y_mm=20, dwell_y_mm=0, hold_ms=100,
                acceleration_mm_s2=2000, peak_speed_mm_s=2000*leg/2,
                dwell_start_us=us(leg), return_start_us=us(leg+.1), cycle_end_us=us(2*leg+.1),
                gate_start_us=us(leg/2), gate_end_us=us(leg/2+.1),
                park_before_us=300000, park_after_us=300000, phases=[])


class Live(unittest.TestCase):
    def session(self, root, offsets=(0, 1), repeats=2, period=None, **kwargs):
        model = plan(quick_profile(), 400, 1, 400, 300, list(offsets), repeats)
        boards = []

        def factory(*args, **kw):
            boards.append(FakeBoard(*args, **kwargs, **kw))
            return boards[-1]
        period = period or live_minimum_period([model])
        cfg = LiveConfig("Test", "202599 / fake", "COM9", period, (model,))
        api = FakeMirion()
        job = LiveSession(cfg, root, api=api, factory=factory)
        job.poll = .05
        return job, boards, api

    def setUp(self):
        patcher = patch.multiple(profiles, COMMAND_OVERHEAD=.2)
        patcher.start()
        self.addCleanup(patcher.stop)
        patcher = patch.multiple(live, COMMAND_OVERHEAD=.2)
        patcher.start()
        self.addCleanup(patcher.stop)

    def rows(self, path):
        with path.open(encoding="utf-8-sig", newline="") as f:
            return list(csv.DictReader(f))

    def test_complete(self):
        with TemporaryDirectory() as root:
            job, boards, api = self.session(root)
            status = job.execute()
            self.assertEqual(status, "Complete", (job.folder/"events.jsonl").read_text(encoding="utf8"))
            written = boards[0].written
            self.assertEqual(written[:4], ["MAL", "MBL", "B 300.000 10", "A 420.000 50"])
            profiles_sent = [w for w in written if w.startswith("PA")]
            self.assertEqual(len(profiles_sent), 4)
            self.assertEqual(profiles_sent[0], "PA 400.000 420.000 143 2000 100")
            self.assertIn("B 301.000 10", written)
            self.assertLess(written.index(profiles_sent[1]), written.index("B 301.000 10"))
            self.assertNotIn("X", written)
            self.assertEqual(api.calls, ["start", "stop"])
            summary = self.rows(job.folder/"summary.csv")
            self.assertEqual([r["status"] for r in summary], ["Complete"]*4)
            self.assertEqual([float(r["b_mm"]) for r in summary], [300, 300, 301, 301])
            for r in summary:
                self.assertGreater(float(r["delta_d1"]), 0)
                self.assertEqual(Decimal(r["end_d1"])-Decimal(r["start_d1"]), Decimal(r["delta_d1"]))
                self.assertEqual(r["unit1"], "mrem")
                self.assertNotIn("delta_d2", r)
                self.assertNotIn("start_d2", r)
                self.assertNotIn("out_s", r)
                self.assertAlmostEqual(float(r["integrated_d1"]),
                                       .012*float(r["effective_window_s"])/3600, delta=1e-8)
                self.assertGreaterEqual(float(r["effective_window_s"]),
                                        (utc().fromisoformat(r["window_end_utc"]) -
                                         utc().fromisoformat(r["window_start_utc"])).total_seconds())
            folder = job.folder/"analysis"
            compact = self.rows(folder/"all_trials.csv")
            self.assertEqual(len(compact), len(summary))
            self.assertEqual([r["b_distance_from_ref_mm"] for r in compact], ["0.000"]*2+["1.000"]*2)
            for b in (300, 301):
                self.assertEqual(self.rows(folder/"by_position"/f"B_{b:.3f}mm.csv"),
                                 [r for r in compact if float(r["b_mm"]) == b])
            for record in compact:
                path = folder/"trials"/f"trial_{int(record['trial']):04d}_B_{float(record['b_mm']):.3f}mm.csv"
                samples = self.rows(path)
                self.assertEqual(len(samples), int(record["readings"]))
                self.assertEqual(samples[0]["sample_role"], "baseline")
                self.assertEqual(samples[-1]["sample_role"], "end")
                self.assertEqual(samples[0]["rx_utc"], record["baseline_rx"])
                self.assertEqual(samples[-1]["rx_utc"], record["end_rx"])
                self.assertEqual(samples[0]["d1"], record["start_d1"])
                self.assertEqual(samples[-1]["d1"], record["end_d1"])
            events = [json.loads(line) for line in (job.folder/"events.jsonl").read_text(encoding="utf8").splitlines()]
            profiles_run = [event for event in events if "edges_utc" in event]
            for r, event in zip(summary, profiles_run):
                self.assertEqual(r["window_start_utc"], event["edges_utc"]["OUT"])
                self.assertAlmostEqual((utc().fromisoformat(r["window_end_utc"]) -
                                        utc().fromisoformat(r["window_start_utc"])).total_seconds(),
                                       job.cfg.period-1, delta=.03)
                self.assertAlmostEqual(event["measured_s"]["out_s"], event["model_s"]["model_out_s"], delta=.02)
            for previous, following in zip(summary, summary[1:]):
                gap = utc().fromisoformat(following["window_start_utc"])-utc().fromisoformat(previous["end_rx"])
                self.assertGreaterEqual(gap.total_seconds(), .9)
            readings = self.rows(job.folder/"detector.csv")
            self.assertTrue(any(r["trial"] == "4" and r["a_mm"] for r in readings))
            log = (job.folder/"rails.log").read_text(encoding="utf8")
            self.assertIn("T PARK", log)
            config = json.loads((job.folder/"config.json").read_text(encoding="utf8"))
            self.assertEqual(config["trials"], 4)

    def test_repeats_per_pulse_recorded(self):
        with TemporaryDirectory() as root:
            base = plan(quick_profile(), 400, 1, 400, 300, [0, 1], 2)
            models = (dict(base, repeats=2), dict(base, profile=dict(quick_profile(), pulse_ms=200), repeats=1))
            period = live_minimum_period(list(models))
            job = LiveSession(LiveConfig("Test", "202599 / fake", "COM9", period, models), root,
                              api=FakeMirion(), factory=lambda *a, **k: FakeBoard(*a, **k))
            job.poll = .05
            self.assertEqual(job.execute(), "Complete", (job.folder/"events.jsonl").read_text(encoding="utf8"))
            config = json.loads((job.folder/"config.json").read_text(encoding="utf8"))
            self.assertEqual(config["trials"], 6)
            self.assertEqual(config["repeats_by_pulse_ms"], {"100": 2, "200": 1})
            expected = [("100", "1", "2"), ("100", "2", "2"), ("200", "1", "1")]*2
            self.assertEqual([(r["pulse_ms"], r["repeat"], r["planned_repeats"])
                              for r in self.rows(job.folder/"plan.csv")], expected)
            for path in (job.folder/"summary.csv", job.folder/"analysis"/"all_trials.csv"):
                self.assertEqual([(r["pulse_ms"], r["repeat"], r["planned_repeats"]) for r in self.rows(path)],
                                 expected)

    def test_maneuvers_logged_with_mirion(self):
        with TemporaryDirectory() as root:
            job, _, _ = self.session(root)
            self.assertEqual(job.execute(), "Complete")
            rows = self.rows(job.folder/"maneuvers.csv")
            self.assertEqual([r["trial"] for r in rows if r["action"] == "DWELL"], ["1", "2", "3", "4"])

    def test_external_detector(self):
        class NoMirion:
            def get(self, endpoint):
                raise AssertionError("Mirion polled")

            def logging(self, action):
                raise AssertionError("Mirion logging")
        with TemporaryDirectory() as root:
            model = plan(quick_profile(), 400, 1, 400, 300, [0, 1], 2)
            boards = []

            def factory(*args, **kw):
                boards.append(FakeBoard(*args, **kw))
                return boards[-1]
            period = live_minimum_period([model])
            cfg = LiveConfig("Ludlum", live.EXTERNAL, "COM9", period, (model,), external=True)
            job = LiveSession(cfg, root, api=NoMirion(), factory=factory)
            self.assertEqual(job.execute(), "Complete",
                             (job.folder/"events.jsonl").read_text(encoding="utf8"))
            self.assertFalse((job.folder/"detector.csv").exists())
            self.assertFalse((job.folder/"analysis").exists())
            config = json.loads((job.folder/"config.json").read_text(encoding="utf8"))
            self.assertTrue(config["external"])
            self.assertFalse(config["mirion_logging"])
            self.assertEqual(len([w for w in boards[0].written if w.startswith("PA")]), 4)
            summary = self.rows(job.folder/"summary.csv")
            self.assertEqual([r["status"] for r in summary], ["Complete"]*4)
            self.assertEqual([float(r["b_mm"]) for r in summary], [300, 300, 301, 301])
            self.assertEqual({r["delta_d1"] for r in summary}, {""})
            starts = [utc().fromisoformat(r["window_start_utc"]) for r in summary]
            for previous, following in zip(starts, starts[1:]):
                self.assertGreaterEqual((following-previous).total_seconds(), period-.02)
            rows = self.rows(job.folder/"maneuvers.csv")
            actions = [r["action"] for r in rows]
            self.assertEqual(actions[:4], ["calibrate_start", "calibrate_end"]*2)
            self.assertEqual([r["axis"] for r in rows[:4]], ["A", "A", "B", "B"])
            stamps = [utc().fromisoformat(r["utc"]) for r in rows]
            for r, stamp in zip(rows, stamps):
                self.assertEqual(datetime.fromisoformat(r["local_time"]), stamp)
            for trial, record in enumerate(summary, 1):
                edges = {r["action"]: r for r in rows if r["trial"] == str(trial)}
                self.assertEqual(edges["OUT"]["utc"], record["window_start_utc"])
                self.assertEqual(edges["window_end"]["utc"], record["window_end_utc"])
                times = [utc().fromisoformat(edges[e]["utc"]) for e in ("OUT", "DWELL", "RETURN", "PARK")]
                self.assertEqual(times, sorted(times))
                self.assertEqual(float(edges["DWELL"]["a_mm"]), model["center"])
                self.assertEqual(float(edges["PARK"]["a_mm"]), model["park"])
                self.assertEqual(edges["DWELL"]["pulse_ms"], "100")
            moves = [r for r in rows if r["action"] in ("move_start", "move_end")]
            self.assertIn(("B", "301.000"), {(r["axis"], r["target_mm"]) for r in moves})

    def test_rehome_schedule(self):
        def homes(positions):
            return list(live.rehome_plan(list(enumerate(positions))))
        self.assertEqual(homes([1]*10), [])
        self.assertEqual(homes([1]*21), [10, 20])
        self.assertEqual(homes([1]*4+[2]*11), [4, 14])
        self.assertEqual(homes([1]*10+[2]*10), [10])

    def test_rehome_between_trials(self):
        with TemporaryDirectory() as root:
            job, boards, _ = self.session(root, repeats=1)
            job.cfg = replace(job.cfg, rehome_a=True)
            self.assertEqual(job.execute(), "Complete")
            commands = boards[0].written
            self.assertEqual(commands[5:9], ["B 301.000 10", "A 20.000 50", "QA", "A 420.000 50"])
            self.assertTrue(commands[9].startswith("PA "))
            self.assertEqual(commands.count("QA"), 1)
            self.assertEqual(commands.count("MBL"), 1)
            self.assertEqual(self.rows(job.folder/"plan.csv")[1]["rehome_a_before"], "B position change")
            first, second = self.rows(job.folder/"summary.csv")
            self.assertLess(first["end_rx"], second["baseline_rx"])

    def test_rehome_fault(self):
        with TemporaryDirectory() as root:
            job, boards, _ = self.session(root, repeats=1, fault_on="A 20.000 50")
            job.cfg = replace(job.cfg, rehome_a=True)
            self.assertIn("FAULT LIMIT", job.execute())
            self.assertEqual(boards[0].written[-1], "A 20.000 50")
            self.assertEqual(len(self.rows(job.folder/"summary.csv")), 1)

    def test_abort(self):
        with TemporaryDirectory() as root:
            job, boards, api = self.session(root)
            job.notify = lambda **data: job.abort.set() if "Trial 2 profile complete" in data.get("message", "") else None
            status = job.execute()
            self.assertTrue(status.startswith("Aborted"), status)
            self.assertEqual(boards[0].written[-1], "X")
            self.assertEqual(len([w for w in boards[0].written if w.startswith("PA")]), 2)
            summary = self.rows(job.folder/"summary.csv")
            self.assertEqual(len(summary), 2)
            self.assertEqual(api.calls, ["start", "stop"])

    def test_stop(self):
        with TemporaryDirectory() as root:
            job, boards, api = self.session(root)
            job.notify = lambda **data: job.stop.set() if "Trial 1 profile complete" in data.get("message", "") else None
            self.assertEqual(job.execute(), "Stopped · A 420.000 mm (park) · B 299.994 mm")
            self.assertNotIn("X", boards[0].written)
            summary = self.rows(job.folder/"summary.csv")
            self.assertEqual([r["status"] for r in summary], ["Complete"])

    def test_fault(self):
        with TemporaryDirectory() as root:
            job, boards, api = self.session(root, fault_on="MBL")
            status = job.execute()
            self.assertIn("FAULT LIMIT", status)
            self.assertFalse([w for w in boards[0].written if w.startswith("P")])

    def test_old_firmware(self):
        with TemporaryDirectory() as root:
            job, boards, api = self.session(root, version="5")
            self.assertIn("Upload firmware", job.execute())
            self.assertEqual(api.calls, ["start", "stop"])

    def test_period(self):
        with TemporaryDirectory() as root:
            job, _, _ = self.session(root, period=1)
            with self.assertRaisesRegex(ValueError, "at least"):
                job.execute()
        p = read(DEFAULT)["cs137", 1000]
        m = plan(p, 430, 1, 430, 300, [0, 31.25], 2)
        with patch.multiple(profiles, COMMAND_OVERHEAD=1):
            self.assertEqual(live_minimum_period([m]), live.ceil(p["cycle_end_us"]/1e4+100)/100)

    def test_limits(self):
        p = dict(quick_profile(), peak_speed_mm_s=1200)
        with self.assertRaisesRegex(ValueError, "exceeds"):
            profiles.check_profile_limits(p)


class Reduce(unittest.TestCase):
    def test_rate_integration(self):
        start = utc()
        end = start+timedelta(seconds=4)
        readings = [(start+timedelta(seconds=seconds),
                     {"d1": (Decimal("1"), "mrem"), "r1": (Decimal(str(rate)), "mrem/h")},
                     []) for seconds, rate in ((0, 1), (1, 3), (4, 5))]
        result = reduce(readings, start, end)
        self.assertEqual(result["delta_d1"], "0")
        self.assertAlmostEqual(float(result["integrated_d1"]), 14/3600)
        readings[1][1].pop("r1")
        result = reduce(readings, start, end)
        self.assertNotIn("integrated_d1", result)
        self.assertIn("r1 incomplete", result["flags"])

    def test_dual_channel_integration(self):
        start = utc()
        end = start+timedelta(seconds=4)
        rows = [(stamp, {"d1": (Decimal("1"), "mrem"), "r1": (Decimal("36"), "mrem/h"),
                         "d2": (Decimal("2"), "µSv(N)"), "r2": (Decimal("18"), "µSv/h(N)")}, [])
                for stamp in (start, end)]
        result = reduce(rows, start, end)
        self.assertEqual(Decimal(result["integrated_d1"]), Decimal(".04"))
        self.assertEqual(Decimal(result["integrated_d2"]), Decimal(".02"))
        self.assertEqual(result["unit2"], "µSv(N)")
        self.assertEqual(result["flags"], [])

    def test_window(self):
        t0 = utc()
        def row(s, d1, d2=None, unit="mrem", issues=()):
            values = {"d1": (Decimal(str(d1)), unit)}
            if d2 is not None:
                values["d2"] = (Decimal(str(d2)), "mrem(N)")
            return t0+timedelta(seconds=s), values, list(issues)
        rows = [row(0, 1.0, 5), row(2, 1.1, 5), row(4, 1.5, 5), row(6, 1.6, 5), row(8, 1.7, 5)]
        start, end = t0+timedelta(seconds=1), t0+timedelta(seconds=5)
        r = reduce(rows, start, end)
        self.assertEqual((r["delta_d1"], r["delta_d2"], r["readings"]), ("0.6", "0", 4))
        self.assertEqual((r["start_d1"], r["end_d1"], r["start_d2"], r["end_d2"]),
                         ("1.0", "1.6", "5", "5"))
        self.assertEqual(r["effective_window_s"], 6)
        self.assertEqual(r["flags"], [])
        self.assertIsNone(reduce(rows[:3], start, end))
        rows[2] = row(4, .5, issues=["d2 missing", "d1 held"])
        r = reduce(rows, start, end)
        self.assertNotIn("delta_d1", r)
        self.assertEqual((r["start_d1"], r["end_d1"]), ("1.0", "1.6"))
        self.assertEqual(r["flags"], ["d1 held", "d1 decreased", "d2 incomplete"])
        rows = [row(0, 1), row(30, 2)]
        self.assertIn("reading gap 30.0 s", reduce(rows, start, end)["flags"])
        # RDS-32: no channel 2 dose, and a rate of 0.0 without a unit.
        rds = ["d2 missing", "r2 missing unit"]
        rows = [row(0, 1.0, issues=rds), row(6, 1.25, issues=rds)]
        r = reduce(rows, start, end)
        self.assertEqual((r["delta_d1"], r["flags"]), ("0.25", []))
        self.assertNotIn("delta_d2", r)
        self.assertNotIn("start_d2", r)
        r = reduce([row(0, 1, unit="mrem"), row(6, 2, unit="Sv")], start, end)
        self.assertIn("d1 unit changed", r["flags"])
        self.assertNotIn("start_d1", r)
        self.assertNotIn("end_d1", r)


class Driver(unittest.TestCase):
    def test_high_ends(self):
        with TemporaryDirectory() as root:
            board = FakeBoard()
            board.steps = {"A":20460, "B":21440}
            rails = Rails("COM9", Path(root)/"rails.log", factory=lambda *a, **k: board)
            rails.open()
            try:
                for axis, first in (("A", 813), ("B", 930)):
                    rails.calibrate(axis, first)
                    rails.move(axis, first, 50)
                    self.assertEqual(rails.rehome(axis, 50), "HIGH")
                    rails.verify(axis, (board.steps[axis]-115)*70/1600)
                self.assertEqual(board.written, ["MAH", "A 813.000 50", "A 875.125 50", "QA",
                                                 "MBH", "B 930.000 50", "QB"])
            finally:
                rails.close()

    def test_bad_span(self):
        with TemporaryDirectory() as root:
            board = FakeBoard()
            rails = Rails("COM9", Path(root)/"rails.log", factory=lambda *a, **k: board)
            rails.open()
            try:
                for steps in (None, 20443):
                    board.steps = {"A":steps}
                    with self.assertRaisesRegex(RailError, "span"):
                        rails.calibrate("A", 100)
                    self.assertFalse(rails.spans)
            finally:
                rails.close()

    def test_link_loss(self):
        with TemporaryDirectory() as root:
            board = FakeBoard()
            rails = Rails("COM9", Path(root)/"rails.log", factory=lambda *a, **k: board)
            rails.open()
            rails.home("A")
            board.read = lambda n: (_ for _ in ()).throw(OSError("unplugged"))
            with self.assertRaisesRegex(RailError, "unplugged"):
                rails.move("A", 100, 50)
            rails.close()

    def test_silence(self):
        with TemporaryDirectory() as root:
            board = FakeBoard()
            rails = Rails("COM9", Path(root)/"rails.log", factory=lambda *a, **k: board)
            rails.open()
            board.status = lambda: None
            with self.assertRaisesRegex(RailError, "No valid status"):
                rails.home("A")
            rails.close()


class Window(unittest.TestCase):
    def test_live_mode(self):
        import app
        qt = app.QApplication.instance() or app.QApplication([])
        with TemporaryDirectory() as root, patch.object(app, "ROOT", Path(root)):
            win = app.Window()
            win.timer.stop()
            win.mode.setCurrentIndex(app.LIVE)
            self.assertTrue(win.form.isRowVisible(win.rehome_a))
            self.assertTrue(win.rehome_a.isChecked())
            self.assertTrue(win.use_profile.isChecked())
            self.assertFalse(win.use_profile.isEnabled())
            self.assertFalse(win.form.isRowVisible(win.duration))
            self.assertTrue(win.form.isRowVisible(win.port))
            win.preview.period.setValue(60)
            win.queue.put(dict(live={"202599 / fake": FakeMirion().get("snapshot")["display_payloads"][0]},
                               state="mock", logging_active=False))
            win.next_poll = float("inf")
            win.tick()
            self.assertFalse(win.start.isEnabled())
            win.live_confirm.click()
            self.assertTrue(win.start.isEnabled(), win.plan_label.text())
            self.assertIn("trials", win.plan_label.text())
            win.preview.period.setValue(1)
            win.selection()
            self.assertFalse(win.start.isEnabled())
            win.close()


if __name__ == "__main__":
    unittest.main()
