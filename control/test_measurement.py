import csv
import unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch

from measurement import Measurement, MeasurementConfig
from profiles import plan
from test_live import FakeBoard, FakeMirion, quick_profile


class Measurements(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = tmp.name
        self.board = FakeBoard()
        self.api = FakeMirion()

    def job(self, static=False):
        model = plan(quick_profile(), 400, 1, 400, 300, [0, 1], 3) if static else None
        cfg = MeasurementConfig("Test", "202599 / fake", "static" if static else "background",
                                .55, "COM9", model)
        job = Measurement(cfg, self.root, api=self.api, factory=lambda *a, **kw: self.board)
        job.poll = .02
        return job

    def rows(self, path):
        with path.open(encoding="utf-8-sig", newline="") as stream:
            return list(csv.DictReader(stream))

    def test_background(self):
        job = self.job()
        with patch("measurement.Rails", side_effect=AssertionError):
            self.assertEqual(job.execute(), "Complete")
        self.assertFalse(self.api.calls)
        self.assertGreater(len(self.rows(job.folder/"background.csv")), 1)
        self.assertEqual(self.rows(job.folder/"summary.csv")[0]["mean_r1"], "0.012")

    def test_static(self):
        job = self.job(True)
        self.assertTrue(job.execute().startswith("Complete ·"))
        summary = self.rows(job.folder/"summary.csv")
        self.assertEqual(len(summary), 2)
        for i, row in enumerate(summary):
            samples = self.rows(job.folder/row["file"])
            self.assertGreater(len(samples), 1)
            self.assertEqual(len(samples), int(row["readings"]))
            self.assertTrue(row["delta_d1"])
            self.assertEqual(float(row["start_d1"]), float(samples[0]["d1"]))
            self.assertEqual(float(row["end_d1"]), float(samples[-1]["d1"]))
            for sample in samples:
                self.assertEqual(float(sample["b_mm"]), 300+i)
                self.assertTrue(row["start_utc"] <= sample["rx_utc"] <= row["end_utc"])
        self.assertEqual([line.split()[0] for line in self.board.written],
                         ["MAL","MBL","A","B","A","A","B","A","A"])
        self.assertAlmostEqual(self.board.pos["A"], job.cfg.model["park"], delta=.045)

    def test_interrupt(self):
        for abort in (False, True):
            job = self.job(True)
            def interrupt(**data):
                if "session" in data:
                    (job.abort if abort else job.stop).set()
            job.notify = interrupt
            result = job.execute()
            self.assertTrue(result.startswith("Aborted" if abort else "Stopped"), result)
            self.assertEqual(self.rows(job.folder/"summary.csv")[0]["status"], "partial")
            if abort:
                self.assertEqual(self.board.written[-1], "X")
            else:
                self.assertAlmostEqual(self.board.pos["A"], job.cfg.model["park"], delta=.045)

    def test_fault_does_not_command_return(self):
        job = self.job(True)
        def fault(**data):
            if "session" in data:
                job.rails.fault = "FAULT LIMIT"
        job.notify = fault
        self.assertIn("Failed", job.execute())
        self.assertAlmostEqual(self.board.pos["A"], job.cfg.model["center"], delta=.045)
        self.assertEqual(self.rows(job.folder/"summary.csv")[0]["status"], "partial")

    def test_window(self):
        import app
        qt = app.QApplication.instance() or app.QApplication([])
        window = app.Window()
        window.timer.stop()
        self.addCleanup(window.close)
        window.next_poll = float("inf")
        for mode, seconds in ((app.BACKGROUND, 600), (app.STATIC, 300)):
            window.mode.setCurrentIndex(mode)
            window.next_poll = float("inf")
            window.queue.put(dict(live={"202599 / fake":self.api.get("snapshot")["display_payloads"][0]},
                                  state="mock"))
            window.tick()
            self.assertEqual(window.form.isRowVisible(window.port), mode == app.STATIC)
            self.assertEqual(window.start.isEnabled(), mode == app.BACKGROUND)
            if mode == app.STATIC:
                window.live_confirm.click()
            with patch.object(window, "launch"):
                window.start.click()
                self.assertEqual(window.job.cfg.seconds, seconds)
                window.job = None
