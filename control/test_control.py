import csv
import json
import os
import tempfile
import unittest
from datetime import timedelta
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from threading import Thread
from time import monotonic, sleep
from unittest.mock import patch

import requests

from experiment import Config, Experiment
from motion import SimulatedMotion
from telemetry import Mirion, historical, inspect_row, synthetic, timestamp, utc


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


class MockHandler(BaseHTTPRequestHandler):
    def do_POST(self):
        self.rfile.read(int(self.headers.get("Content-Length", 0)))
        self.server.calls.append(self.path)
        body = b'{"ok":true,"changed":true}'
        self.send_response(200)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(body)


class MockLogger:
    def __init__(self, server):
        self.server = server

    def request(self, action):
        with requests.Session() as client:
            client.trust_env = False
            url = f"http://127.0.0.1:{self.server.server_port}/logging/{action}"
            response = client.post(url, json={}, timeout=2, allow_redirects=False)
            if response.status_code != 200 or not response.json()["changed"]:
                raise ConnectionError(action)

    def start(self):
        self.request("start")

    def stop(self):
        self.request("stop")


class Tests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.cfg = Config("Test", "SIM-01", .03, 2)

    def job(self, **kwargs):
        return Experiment(self.cfg, SimulatedMotion(delay=0), self.root, **kwargs)

    def test_logging(self):
        with HTTPServer(("127.0.0.1", 0), MockHandler) as server:
            server.calls = []
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                for _ in range(2):
                    job = self.job(logger=MockLogger(server))
                    self.assertEqual(job.execute(), "Complete")
                    rows = read(job.folder/"summary.csv")
                    self.assertEqual(len(rows), 2)
                    self.assertGreater(float(rows[0]["delta_d1"]), 0)
                self.assertEqual(len(list(self.root.iterdir())), 2)
                job = self.job(logger=MockLogger(server))
                job.notify = lambda **data: job.abort.set() if "row" in data else None
                self.assertEqual(job.execute(), "Aborted")
                self.assertEqual(server.calls, ["/logging/start", "/logging/stop"]*3)
            finally:
                server.shutdown()
                thread.join()

    def test_cancel(self):
        for action, status, position in [("abort", "Aborted", "halted"), ("stop", "Stopped", "home")]:
            job = self.job()
            job.notify = lambda **data: getattr(job, action).set() if "row" in data else None
            self.assertEqual(job.execute(), status)
            self.assertEqual(job.motion.positions, (position, position))
            self.assertEqual(read(job.folder/"summary.csv")[0]["delta_d1"], "")

    def test_failures(self):
        job = self.job()
        job.motion.fault = True
        self.assertIn("fault", job.execute())
        with patch("requests.Session.get", side_effect=requests.Timeout):
            with self.assertRaises(requests.Timeout):
                Mirion().get("snapshot")
        job = self.job()
        with patch.object(job.logger, "start", side_effect=ConnectionError("offline")):
            self.assertIn("offline", job.execute())
            self.assertFalse((job.folder/"summary.csv").exists())

    def test_quality(self):
        row = synthetic("SIM-02", 0)
        row.update(d2="", r1="NaN", u2r="")
        values, issues = inspect_row(row, utc())
        self.assertEqual(set(values), {"d1"})
        self.assertEqual(len(issues), 3)
        self.assertEqual(inspect_row(row, utc()+timedelta(seconds=6))[0], {})

    def test_replay(self):
        for change in [dict(d2=""), dict(d2="NaN"), dict(u2d="µSv"), dict(d2=0)]:
            rows = [synthetic("SIM-01", n) for n in (0, 1)]
            rows[1].update(change, ts_rx_iso=(timestamp(rows[0])+timedelta(seconds=1)).isoformat())
            self.cfg = Config("Replay", "SIM-01", 1, 1, "fixture")
            with patch("experiment.historical", return_value=(r for r in rows)):
                job = self.job()
                self.assertIn("flags", job.execute())
                summary = read(job.folder/"summary.csv")[0]
                self.assertEqual(summary["delta_d2"], "")
                self.assertEqual(summary["delta_d1"], "0.001")
                self.assertEqual(json.loads(read(job.folder/"run_001.csv")[1]["raw_json"]), rows[1])

    def test_local_logs(self):
        logs = Path.home()/"Documents"/"Mirion Data Logger"/"logs"
        files = list(logs.rglob("Log_*.csv"))
        if not files:
            self.skipTest("No local detector logs")
        for path in files:
            rows = list(historical(path))
            for row in rows:
                inspect_row(row, timestamp(row))
            if len(rows) < 2:
                continue
            span = (timestamp(rows[-1]) - timestamp(rows[0])).total_seconds()
            self.cfg = Config("Historical", rows[0]["sn"], span, 1, str(path))
            job = self.job()
            with patch.object(job.abort, "wait", return_value=False):
                self.assertTrue(job.execute().startswith("Complete"), path)
            self.assertEqual([json.loads(r["raw_json"]) for r in read(job.folder/"run_001.csv")], rows)
            summary = read(job.folder/"summary.csv")[0]
            if any(timestamp(a) == timestamp(b) for a, b in zip(rows, rows[1:])):
                self.assertIn("duplicate timestamp", summary["flags"])
                self.assertEqual(summary["delta_d1"], "")

    def test_desktop(self):
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        import app
        qt = app.QApplication.instance() or app.QApplication([])
        with patch.object(app, "ROOT", self.root):
            window = app.Window()
            window.show()
            window.duration.setValue(.1)
            window.start.click()
            deadline = monotonic()+5
            while window.job and monotonic() < deadline:
                qt.processEvents()
                sleep(.02)
            self.assertEqual(window.status.text(), "Complete")
            self.assertEqual(window.progress.value(), 100)
            window.close()
