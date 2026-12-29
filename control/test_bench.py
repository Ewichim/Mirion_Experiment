import os
os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
import csv
import json
from datetime import timedelta
from tempfile import TemporaryDirectory
from pathlib import Path
import unittest
from unittest.mock import patch, MagicMock

import app
import interval
from experiment import Experiment, Config
from profiles import DEFAULT, SWEEP_ALL, read, plan, position, timeline, minimum_period


class Commissioning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt = app.QApplication.instance() or app.QApplication([])
        cls.profiles = read(DEFAULT)

    def test_journal_disconnect(self):
        from telemetry import synthetic
        with TemporaryDirectory() as root, patch.object(app,"ROOT",Path(root)), patch("bench.serial.Serial") as serial:
            win = app.Window()
            win.timer.stop()
            win.preview.center.setValue(450)
            win.preview.auto.setChecked(True)
            win.preview.pulses.setText(SWEEP_ALL)
            win.preview.sweep.setChecked(True)
            win.mode.setCurrentIndex(2)
            win.next_poll = float("inf")
            detector = "SIM-01 / mock"
            row = dict(synthetic("SIM-01",0),iface="mock")
            win.queue.put(dict(live={detector:row},state="mock",logging_active=True))
            win.tick()
            win.open_record.click()
            folder = win.journal.folder
            win.mark_record.click()
            win.queue.put(dict(live={"other / mock":dict(row,sn="other")},state="mock"))
            win.tick()
            self.assertEqual(win.detector.currentText(),detector)
            win.end_record.click()
            win.close()
            serial.assert_not_called()
            records = [json.loads(line) for line in (folder/"events.jsonl").read_text(encoding="utf8").splitlines()]
            self.assertEqual(records[-1]["event"],"operator_interrupted")
            self.assertIsNone(records[-1]["snapshot"])
            self.assertIn("Detector unavailable",records[-1]["flags"])
            self.assertEqual(records[2]["snapshot"]["sn"],"SIM-01")
            self.assertEqual(len((folder/"plan.csv").read_text().splitlines()),11)

    def test_external_not_carried(self):
        import presets
        with TemporaryDirectory() as root, patch.object(app,"ROOT",Path(root)), patch("bench.serial.Serial"):
            win = app.Window()
            win.timer.stop()
            win.next_poll = float("inf")
            win.mode.setCurrentIndex(app.STATIC)
            win.external.setChecked(True)
            path = Path(root)/"preset.json"
            presets.save(win, path)
            self.assertNotIn("external", json.loads(path.read_text(encoding="utf8"))["settings"])
            win.mode.setCurrentIndex(2)
            self.assertFalse(win.external.isChecked())
            win.mode.setCurrentIndex(app.STATIC)
            win.external.setChecked(True)
            data = json.loads(path.read_text(encoding="utf8"))
            data["settings"]["external"] = True   # preset saved by the earlier version
            path.write_text(json.dumps(data), encoding="utf8")
            presets.load(win, path)
            self.assertFalse(win.external.isChecked())
            win.close()

    def test_journal_complete(self):
        from journal import Journal
        with TemporaryDirectory() as root:
            m = plan(self.profiles["ambe",1000],450,1,300,350,[0],1)
            journal = Journal(Path(root),"one / mock",[m],15)
            journal.mark(None,False)
            journal.mark(None,False)
            self.assertTrue(journal.closed)
            self.assertEqual(journal.index,1)
            with self.assertRaises(ValueError):
                journal.mark(None,False)

    def test_geometry(self):
        self.assertEqual(len(self.profiles),20)
        for p in self.profiles.values():
            for sign in (-1,1):
                m = plan(p,450,sign,222,320,[0,45],2)
                self.assertAlmostEqual(position(m,0),m["park"])
                self.assertAlmostEqual(position(m,p["dwell_start_us"]/1e6),450,places=2)
                self.assertAlmostEqual(position(m,p["cycle_end_us"]/1e6),m["park"],places=2)
        for center,offset in [(200,0),(450,700),(450,float("nan"))]:
            with self.assertRaises(ValueError):
                plan(self.profiles["ambe",1000],center,1,222,320,[offset],1)
        with self.assertRaises(ValueError):
            plan(self.profiles["ambe",1000],450,1,222,320,[0],1,park=33)

    def test_fixed_period(self):
        p = self.profiles["ambe",4000]
        m = plan(p,450,1,222,320,[0,10,5],2)
        minimum = minimum_period(p["cycle_end_us"]/1e6,m["positions"])
        self.assertEqual(minimum,6.06)
        with self.assertRaises(ValueError):
            list(timeline(m,6.05))
        self.assertEqual(list(timeline(m,8)),[(0,320,1),(8,320,2),(16,330,1),
                                             (24,330,2),(32,325,1),(40,325,2)])

    def test_capture_and_console(self):
        with TemporaryDirectory() as root, patch("preview.SETTINGS",Path(root)/"references.json"):
            preview = app.Preview()
            bench = app.Bench(Path(root),preview)
            bench.idle = True
            bench.positions = {"A":501.25,"B":100.5}
            bench.capture("A")
            bench.capture("B")
            restored = app.Preview()
            self.assertEqual((restored.center.value(),restored.ref.value()),(501.25,100.5))
            bench.timer.stop()
            with patch("bench.serial.Serial") as port, patch("builtins.input",return_value="INERT"), \
                 patch.object(interval,"ROOT",Path(root)), patch("builtins.print"):
                def reply(a,b,done=True):
                    return (("DONE\n" if done else "")+f"BENCH3 100 IDLE {a} 00 {b} 00\n").encode()
                port.return_value.read.side_effect = [
                    reply("?","?",False),reply("5.031","?"),reply("5.031","5.031"),
                    reply("100.000","5.031"),b"",reply("100.000","110.500"),
                    reply("110.000","110.500"),reply("100.000","110.500")]
                from argparse import Namespace
                args = Namespace(start=100,turn=110,speed=10,distances="10",period=5,
                                 repeats=1,play=True,port="COM7")
                interval.inert(args,{"ref":100.5},[10])
                commands = [c.args[0].strip() for c in port.return_value.write.call_args_list
                            if c.args[0]!=b"S\n"]
                self.assertEqual(commands,[b"HA",b"HB",b"A 100.000 10",b"B 110.500 10",
                                           b"A 110.000 10",b"A 100.000 10",b"X"])

    def test_trials(self):
        with TemporaryDirectory() as root:
            p = self.profiles["ambe",1000]
            m = plan(p,450,1,222,320,[0,45],2)
            cfg = Config("Offline","SIM-01",p["cycle_end_us"]/1e6,4,preview=m)
            motion = MagicMock()
            job = Experiment(cfg,motion,root)
            from telemetry import synthetic, utc
            def rows():
                start = utc()
                for elapsed in (0,cfg.seconds):
                    stamp = start+timedelta(seconds=elapsed)
                    row = synthetic("SIM-01",elapsed)
                    row["ts_rx_iso"] = stamp.isoformat()
                    yield row,stamp,elapsed
            job.samples = rows
            self.assertEqual(job.execute(),"Complete")
            motion.command.assert_not_called()
            with (job.folder/"summary.csv").open(encoding="utf-8-sig") as f:
                self.assertEqual([float(r["b_mm"]) for r in csv.DictReader(f)],[320,320,365,365])
            events = (job.folder/"events.jsonl").read_text()
            self.assertEqual(events.count("gate open"),4)
            self.assertEqual(events.count("Virtual B set"),2)

    def test_bench4_controls(self):
        from PySide6.QtTest import QTest
        from PySide6.QtCore import Qt
        b = app.Bench(Path("."),app.Preview())
        b.timer.stop()
        b.version = "4"
        b.verified = b.idle = True
        b.link = MagicMock()
        b.update_controls()
        b.begin_hold("A+")
        b.link.write.assert_called_with(b"UA+\n")
        b.end_hold()
        b.link.write.assert_called_with(b"STOP\n")
        b.positions = {"A":100,"B":700}
        b.idle = True
        b.update_controls()
        b.custom["A"].click()
        for field,text in [(b.manual_speed["A"],"200"),(b.jog,"500")]:
            field.selectAll()
            QTest.keyClicks(field,text)
            QTest.keyClick(field,Qt.Key_Return)
        b.manual("B","+")
        self.assertIn("Blocked",b.progress.text())
        b.manual("A","+")
        b.link.write.assert_called_with(b"JA +500.000 200\n")
        b.close_link()

    def test_sweep(self):
        preview = app.Preview()
        preview.auto.setChecked(True)
        preview.center.setValue(450)
        preview.ref.setValue(300)
        preview.reverse_b.setChecked(False)
        preview.offsets.setText("0,10")
        preview.repeat.setValue(2)
        preview.pulses.setText(SWEEP_ALL)
        preview.sweep.click()
        preview.play.click()
        self.assertEqual(len(preview.schedule),40)
        self.assertEqual(preview.schedule[19][3]["profile"]["pulse_ms"],10000)
        self.assertEqual(preview.schedule[20][1:3],(310,1))
        self.assertEqual(preview.schedule[20][3]["profile"]["pulse_ms"],1000)
        preview.stop_playback()

    def test_sweep_selected_pulses(self):
        preview = app.Preview()
        preview.auto.setChecked(True)
        preview.center.setValue(450)
        preview.ref.setValue(300)
        preview.reverse_b.setChecked(False)
        preview.offsets.setText("0,10")
        preview.repeat.setValue(2)
        preview.sweep.click()
        self.assertEqual(preview.pulses.text(),"1, 2, 3, 4, 7, 10")
        self.assertEqual([m["profile"]["pulse_ms"] for m in preview.models],
                         [1000,2000,3000,4000,7000,10000])
        self.assertIn("24 trials",preview.info.text())
        preview.play.click()
        self.assertEqual(len(preview.schedule),24)
        self.assertEqual(preview.schedule[11][3]["profile"]["pulse_ms"],10000)
        self.assertEqual(preview.schedule[12][1:3],(310,1))
        self.assertEqual(preview.schedule[12][3]["profile"]["pulse_ms"],1000)
        preview.stop_playback()
        preview.pulses.setText("10, 2,2")
        self.assertEqual([m["profile"]["pulse_ms"] for m in preview.models],[2000,10000])
        for bad in ("", "0", "11", "1.5", "a"):
            preview.pulses.setText(bad)
            self.assertEqual(preview.models,[])
            self.assertIn("Preview unavailable",preview.info.text())

    def test_sweep_repeats_per_pulse(self):
        from profiles import pulse_plan, sweep_schedule
        self.assertEqual(pulse_plan("10x2, 1x5, 3", 4), [(1,5),(3,4),(10,2)])
        self.assertEqual(pulse_plan("2X3, 2x3"), [(2,3)])
        for bad in ("1x0", "1x", "1x1001", "2x3, 2x4", "x3", "11x2"):
            with self.assertRaises(ValueError):
                pulse_plan(bad, 4)
        preview = app.Preview()
        preview.auto.setChecked(True)
        preview.center.setValue(450)
        preview.ref.setValue(300)
        preview.reverse_b.setChecked(False)
        preview.offsets.setText("0,10")
        preview.repeat.setValue(2)
        preview.sweep.click()
        preview.pulses.setText("1x3, 2, 4x1")
        self.assertEqual([(m["profile"]["pulse_ms"], m["repeats"]) for m in preview.models],
                         [(1000,3),(2000,2),(4000,1)])
        self.assertIn("1 s ×3, 2 s ×2, 4 s ×1", preview.info.text())
        self.assertIn("12 trials", preview.info.text())
        schedule = sweep_schedule(preview.models, 30)
        self.assertEqual([(s[1], s[2], s[3]["profile"]["pulse_ms"]) for s in schedule[:7]],
                         [(300,1,1000),(300,2,1000),(300,3,1000),(300,1,2000),(300,2,2000),(300,1,4000),(310,1,1000)])
        self.assertEqual(len(schedule), 12)
        preview.pulses.setText("1x3, 1x4")
        self.assertEqual(preview.models, [])

    def test_manual_speeds(self):
        b = app.Bench(Path("."),app.Preview())
        b.timer.stop()
        b.version = "3"
        b.verified = b.idle = True
        b.update_controls()
        with patch.object(b,"send") as send:
            b.custom["B"].click()
            b.manual_speed["B"].setValue(7)
            b.manual("B","-")
            send.assert_called_with("JB -1.000 7")
            b.manual("A","+")
            send.assert_called_with("JA +1.000")
            b.custom["A"].click()
            b.manual_speed["A"].setValue(15)
            b.targets["A"].setValue(120)
            b.manual("A","G")
            send.assert_called_with("A 120.000 15")
            b.manual("A","H")
            send.assert_called_with("HA")
            moves = b.moves(100,120,8,[200])
            self.assertEqual(next(moves),("B",200," 10",0))
            self.assertEqual(next(moves),("A",120," 8",0))
            b.custom["B"].click()
            b.manual("B","+")
            send.assert_called_with("JB +1.000")

    def test_timed_shuttle(self):
        with TemporaryDirectory() as root, patch("bench.serial.Serial") as port, patch("bench.monotonic") as clock:
            clock.return_value = 0
            b = app.Bench(Path(root),app.Preview())
            b.confirm.click()
            b.connect.click()
            def status(a=100,bpos=200,done=False):
                row = f"BENCH2 100 IDLE {a:.3f} 00 {bpos:.3f} 00\n"
                port.return_value.read.return_value = (("DONE\n" if done else "")+row).encode()
                b.poll()
            status()
            b.targets["A"].setValue(110)
            b.stops.setText("210,230")
            b.interval.setValue(7)
            b.repeats.setValue(2)
            b.start_loop()
            status()
            write = port.return_value.write
            write.assert_called_with(b"B 210.000\n")
            status(bpos=210,done=True)
            write.assert_called_with(b"A 110.000 10\n")
            status(110,210,True)
            write.assert_called_with(b"A 100.000 10\n")
            status(100,210,True)
            for second in range(1,7):
                clock.return_value = second
                status(100,210)
                write.assert_called_with(b"S\n")
            clock.return_value = 7
            status(100,210)
            write.assert_called_with(b"A 110.000 10\n")
            status(110,210,True)
            status(100,210,True)
            write.assert_called_with(b"B 230.000\n")
            b.abort.click()
            status(100,230,True)
            write.assert_called_with(b"X\n")
            self.assertIsNone(b.sequence)
            b.close_link()

    def test_manual(self):
        with TemporaryDirectory() as root, patch("bench.serial.Serial") as port, patch.object(app,"ROOT",Path(root)):
            win = app.Window()
            win.show()
            win.tabs.setCurrentIndex(1)
            self.qt.processEvents()
            self.assertEqual(win.preview.choice.count(),20)
            self.assertTrue(win.preview.plot.model)
            win.preview.plot.grab()
            win.tabs.setCurrentIndex(2)
            b = win.bench
            b.confirm.click()
            b.connect.click()
            port.return_value.read.side_effect = [b"old firmware\n", b"BENCH1 55 ID", b"LE ? 00 ? 00\r\n"]
            b.poll()
            b.poll()
            b.manual("A","H")
            self.assertFalse(b.verified)
            b.poll()
            self.assertTrue(b.verified)
            b.manual("B","-")
            port.return_value.write.assert_called_with(b"JB -1.000\n")
            b.manual("A","H")
            port.return_value.write.assert_called_with(b"JB -1.000\n")
            b.abort.click()
            port.return_value.write.assert_called_with(b"X\n")
            b.deadline = 0
            b.poll()
            self.assertIsNone(b.link)
            self.assertFalse(b.controls.isEnabled())
            win.close()
