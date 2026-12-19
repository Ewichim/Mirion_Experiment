import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import app
import timing


class Dashboard(unittest.TestCase):
    def setUp(self):
        self.qt = app.QApplication.instance() or app.QApplication([])
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.win = app.Window()
        self.win.timer.stop()
        self.addCleanup(self.win.close)

    def test_restore_and_time(self):
        w = self.win
        w.mode.setCurrentIndex(app.LIVE)
        w.detector.addItem("A / 1")
        w.preview.choice.setCurrentIndex(2)
        w.preview.offsets.setText("0, 20")
        w.preview.reverse_b.setChecked(True)
        w.preview.ref.setValue(300)
        w.preview.repeat.setValue(11)
        w.preview.period.setValue(20)
        w.estimate_run()
        self.assertEqual(w.estimate.homes, (10, 11, 21))
        expected = w.estimate.total
        w.rehome_a.setChecked(False)
        w.estimate_run()
        self.assertLess(w.estimate.total, expected)
        w.rehome_a.setChecked(True)
        path = str(self.folder/"saved.json")
        with patch.object(app.QFileDialog, "getSaveFileName", return_value=(path,"")):
            w.save_plan.click()
        w.preview.offsets.setText("0")
        w.preview.choice.setCurrentIndex(0)
        w.mode.setCurrentIndex(app.BACKGROUND)
        w.live_confirm.setChecked(True)
        with patch.object(app.QFileDialog, "getOpenFileName", return_value=(path,"")):
            w.load_plan.click()
        w.estimate_run()
        self.assertEqual(w.estimate.total, expected)
        self.assertEqual(w.preview.choice.currentIndex(), 2)
        self.assertEqual(w.detector.currentText(), "A / 1")
        self.assertFalse(w.live_confirm.isChecked())
        self.assertFalse(w.start.isEnabled())

    def test_summary_refresh(self):
        viewer = self.win.results
        path = self.folder/"summary.csv"
        path.write_text("b_mm,pulse_ms,delta_d1,unit1,status,flags\n10,2000,1,mrem,Complete,\n")
        viewer.refresh(self.folder)
        viewer.axis.setCurrentIndex(2)
        viewer.table.selectRow(0)
        with path.open("a") as out:
            out.write("20,3000,2,mrem,Flagged,gap\n30,4000,3,Sv,Complete,\n")
        viewer.refresh(self.folder)
        self.assertEqual(viewer.chart.points, [(2,1,False,0),(3,2,True,1)])
        self.assertEqual(viewer.chart.selected, 0)
        self.assertEqual(viewer.metric.count(), 2)

    def test_static_estimate(self):
        model = dict(park=50, center=430, positions=[300,400])
        first = timing.stationary(300, model)
        self.assertGreater(first.starts[1]-first.starts[0], 310)
        self.assertEqual(round(timing.stationary(600, model).total-first.total), 600)
        self.assertEqual(timing.duration(3601), "01:00:01")

    def test_accelerated_replay(self):
        path = self.folder/"log.csv"
        path.write_text("ts_rx_iso\n2026-01-01T00:00:00Z\n2026-01-01T00:00:02Z\n")
        self.assertAlmostEqual(timing.replay_seconds(path, 10), .3)
