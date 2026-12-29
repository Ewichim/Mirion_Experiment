"""Windows desktop entry point."""
import sys
import os
from pathlib import Path
from queue import Empty, Queue
from threading import Thread
from time import monotonic

from PySide6.QtCore import QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit,
    QProgressBar, QPushButton, QSpinBox, QVBoxLayout, QWidget, QTabWidget, QScrollArea,
)
from preview import Preview
from bench import Bench
from journal import Journal
import presets
import timing
from results import Results

from experiment import Config, Experiment
from live import EXTERNAL, LiveConfig, LiveSession, REHOME_INTERVAL

EXTERNAL_NOTE = (" · External detector: Mirion not used · start its logging first and check its "
                 "clock against this PC · rail timestamps go to maneuvers.csv")
from measurement import Measurement, MeasurementConfig
from motion import SimulatedMotion
from profiles import WINDOW_GUARD, live_minimum_period
from telemetry import Mirion, historical, inspect_row, utc

LIVE, STATIC, BACKGROUND = 3, 4, 5
MIRION = (2, LIVE, STATIC, BACKGROUND)

ROOT = Path(__file__).resolve().parent / "sessions"


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Neutronics  /  Experiment console")
        self.resize(1150, 840)
        self.estimate = None
        self.estimate_key = None
        self.detail = ""
        self.results_due = 0
        self.queue = Queue()
        self.job = None
        self.journal = None
        self.logging_active = None
        self.path = ""
        self.polling = False
        self.next_poll = 0
        self.live = {}
        self.api = Mirion()
        self.setStyleSheet("""
            QWidget { background: #f3f6fa; color: #17314a; font: 10pt 'Segoe UI' }
            QGroupBox { font-weight: bold; margin-top: 14px; padding: 16px 8px 8px;
                        border: 1px solid #c4d1df; border-radius: 7px }
            QGroupBox::title { subcontrol-origin: margin; left: 10px }
            QLineEdit, QComboBox, QAbstractSpinBox, QPlainTextEdit {
                background: white; padding: 5px; border: 1px solid #b1c1d3; border-radius: 4px }
            QPushButton { background: #23526f; color: white; padding: 8px 16px; border-radius: 5px }
            QPushButton#start { background: #00756d }
            QPushButton#abort { background: #a63241 }
            QPushButton:disabled, QPushButton#abort:disabled, QPushButton#start:disabled {
                background: #dae2eb; color: #637589 }
            QProgressBar { border: 1px solid #c4d1df; text-align: center }
            QProgressBar::chunk { background: #72d4c1 }
        """)
        layout = QVBoxLayout(self)
        title = QLabel("Experiment console")
        title.setStyleSheet("font: bold 18pt 'Segoe UI'")
        header = QHBoxLayout()
        layout.addLayout(header)
        header.addWidget(title)
        header.addStretch()
        self.save_plan = QPushButton("Save configuration")
        self.load_plan = QPushButton("Load configuration")
        header.addWidget(self.save_plan)
        header.addWidget(self.load_plan)
        self.save_plan.clicked.connect(lambda: self.configuration(True))
        self.load_plan.clicked.connect(lambda: self.configuration(False))
        self.clock_label = QLabel()
        self.clock_label.setStyleSheet("font-weight: bold; color: #00756d")
        self.clock_label.setToolTip("Estimated hh:mm:ss. Initial homing assumes mid-travel. Detector waits average 4 s per reading.")
        layout.addWidget(self.clock_label)
        self.progress = QProgressBar()
        layout.addWidget(self.progress)
        running_bar = QHBoxLayout()
        layout.addLayout(running_bar)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self.preview = Preview()
        self.bench = Bench(ROOT,self.preview)
        self.results = Results()
        dashboard = QWidget()
        for page,title in ((dashboard,"Session & Mirion"),(self.preview,"Profile & references"),
                           (self.bench,"Manual calibration"),(self.results,"Results")):
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setWidget(page)
            self.tabs.addTab(scroll,title.replace("&", "&&"))
        self.tabs.currentChanged.connect(lambda index: self.preview.stop_playback() if index!=1 else None)
        layout = QVBoxLayout(dashboard)
        self.use_profile = QCheckBox("Use offline profile and B sequence from Profile & references")
        layout.addWidget(self.use_profile)
        layout.addWidget(QLabel("Live and static runs first measure both rails end to end · Background records without motion"))
        panels = QHBoxLayout()
        layout.addLayout(panels)
        self.setup = QGroupBox("Session")
        panels.addWidget(self.setup)
        form = QFormLayout(self.setup)
        self.name = QLineEdit("Bench test")
        self.mode = QComboBox()
        self.mode.addItems(["Synthetic", "CSV replay", "Mirion monitor · GET only",
                            "Live · rails + Mirion", "Static exposure · rails + Mirion", "Background · Mirion"])
        self.browse = QPushButton("Choose detector CSV…")
        self.detector = QComboBox()
        self.duration = QDoubleSpinBox()
        self.duration.setRange(.1, 86400)
        self.duration.setValue(10)
        self.duration.setSuffix(" s")
        self.count = QSpinBox()
        self.count.setRange(1, 10000)
        self.fault = QCheckBox("Simulate rail fault")
        form.addRow("Experiment", self.name)
        form.addRow("Source", self.mode)
        form.addRow(self.browse)
        form.addRow("Detector", self.detector)
        form.addRow("Exposure", self.duration)
        self.minutes = {}
        for mode, label, default in ((STATIC, "Hold per position", 5), (BACKGROUND, "Background duration", 10)):
            field = QDoubleSpinBox()
            field.setRange(.01, 1440)
            field.setValue(default)
            field.setSuffix(" min")
            field.valueChanged.connect(self.selection)
            self.minutes[mode] = field
            form.addRow(label, field)
        form.addRow("Repetitions", self.count)
        form.addRow(self.fault)
        self.port = QLineEdit("COM4")
        self.live_confirm = QCheckBox("Area clear, independent stop at hand, switches checked")
        self.rehearsal = QCheckBox("Inert rehearsal · no source fitted")
        self.mirion_log = QCheckBox("Also record a Mirion Data Logger session")
        self.mirion_log.setChecked(True)
        self.rehome_a = QCheckBox(f"Re-home A at nearest switch every {REHOME_INTERVAL} trials or when B changes")
        self.rehome_a.setChecked(True)
        self.rehome_a.setToolTip("Pauses between trials for homing and a fresh detector reading. Later trials may start later.")
        self.external = QCheckBox("External detector (e.g. Ludlum 9DP*) · no Mirion · log rail timestamps only")
        self.external.setToolTip("Runs the rails on the same schedule without the Mirion Data Logger. "
                                 "Every maneuver is written to maneuvers.csv (UTC and local time) "
                                 "for matching the detector's own log afterwards.")
        self.plan_label = QLabel()
        self.plan_label.setWordWrap(True)
        form.addRow("Rail port", self.port)
        for w in (self.live_confirm, self.rehearsal, self.external, self.mirion_log, self.rehome_a, self.plan_label):
            form.addRow(w)
        self.form = form
        self.live_confirm.toggled.connect(self.selection)
        self.external.toggled.connect(lambda on: (self.mirion_log.setEnabled(not on), self.selection()))
        data = QGroupBox("Telemetry")
        panels.addWidget(data, 1)
        grid = QGridLayout(data)
        self.connection = QLabel()
        self.connection.setWordWrap(True)
        grid.addWidget(self.connection, 0, 0, 1, 3)
        for n, label in enumerate(["Channel", "Cumulative", "Dose rate"]):
            grid.addWidget(QLabel(label), 1, n)
        self.cells = {}
        for i in "12":
            grid.addWidget(QLabel(i), int(i)+1, 0)
            for j, kind in enumerate("dr"):
                cell = QLabel("—")
                cell.setStyleSheet("font-weight: bold; color: #006c65")
                grid.addWidget(cell, int(i)+1, j+1)
                self.cells[kind+i] = cell
        self.quality = QLabel()
        self.quality.setWordWrap(True)
        grid.addWidget(self.quality, 4, 0, 1, 3)
        self.launch_logger = QPushButton("Open Mirion Data Logger")
        self.launch_logger.clicked.connect(self.open_mirion)
        grid.addWidget(self.launch_logger, 5, 0, 1, 3)
        self.journal_bar = QWidget()
        journal_buttons = QHBoxLayout(self.journal_bar)
        self.open_record = QPushButton("Open trial journal")
        self.mark_record = QPushButton("Mark trial start")
        self.end_record = QPushButton("Close journal")
        for button in (self.open_record,self.mark_record,self.end_record):
            journal_buttons.addWidget(button)
        self.open_record.clicked.connect(self.open_journal)
        self.mark_record.clicked.connect(lambda: self.journal_event("mark"))
        self.end_record.clicked.connect(lambda: self.journal_event("close"))
        layout.addWidget(self.journal_bar)
        self.status = QLabel("Ready")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.start, self.stop, self.abort = [QPushButton(s) for s in ("Start", "Stop", "Abort")]
        layout.addWidget(self.start)
        self.active_status = QLabel()
        self.active_status.setWordWrap(True)
        running_bar.addWidget(self.active_status, 1)
        running_bar.addWidget(self.stop)
        running_bar.addWidget(self.abort)
        for button in (self.start, self.stop, self.abort):
            button.setObjectName(button.text().lower())
        self.running_controls(False)
        self.stop.setToolTip("Live: finish the current trial and leave A at park")
        self.abort.setText("Abort · Esc")
        self.abort.setToolTip("Live: stop both rails at once · positions become unknown")
        # Window-wide, so it works from any tab; enabled only while a session runs,
        # when the manual tab's own Esc is disabled.
        self.escape = QShortcut(QKeySequence("Esc"), self)
        self.escape.activated.connect(lambda: self.cancel(True))
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        layout.addWidget(self.log)
        self.mode.currentIndexChanged.connect(self.source)
        self.detector.currentIndexChanged.connect(self.selection)
        self.browse.clicked.connect(self.choose)
        self.start.clicked.connect(self.begin)
        self.stop.clicked.connect(lambda: self.cancel(False))
        self.abort.clicked.connect(lambda: self.cancel(True))
        self.use_profile.toggled.connect(self.profile_mode)
        self.tabs.currentChanged.connect(lambda index: self.selection())
        self.source()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(75)

    def configuration(self, saving):
        if self.job or self.bench.link or self.journal:
            return
        picker = QFileDialog.getSaveFileName if saving else QFileDialog.getOpenFileName
        action = "Save" if saving else "Load"
        path, _ = picker(self, action+" configuration", str(ROOT.parent), "Experiment (*.json)")
        if not path:
            return
        try:
            if saving:
                presets.save(self, path)
            else:
                presets.load(self, path)
                self.tabs.setCurrentIndex(0)
            self.status.setText(("Saved " if saving else "Loaded ")+Path(path).name)
            self.log.appendPlainText(self.status.text())
        except Exception as exc:
            from PySide6.QtWidgets import QMessageBox
            QMessageBox.warning(self, action+" configuration", str(exc))

    def estimate_run(self):
        mode, p = self.mode.currentIndex(), self.preview
        key = (mode, self.path, p.models, p.period.value(), self.rehome_a.isChecked(),
               self.use_profile.isChecked(), self.count.value(), self.duration.value(),
               self.minutes[STATIC].value(), self.minutes[BACKGROUND].value(), p.sweep.isChecked())
        if key == self.estimate_key:
            return
        self.estimate_key = key
        self.estimate = None
        try:
            if mode == LIVE:
                models, minimum, _ = self.live_plan()
                if p.period.value() < minimum:
                    raise ValueError()
                self.estimate = timing.dynamic(models, p.period.value(), self.rehome_a.isChecked())
            elif mode in self.minutes:
                if mode == STATIC and (not p.models or p.sweep.isChecked()):
                    raise ValueError()
                self.estimate = timing.stationary(self.minutes[mode].value()*60,
                                                  p.models[0] if mode == STATIC else None)
            elif mode < 2:
                if self.use_profile.isChecked():
                    if not p.models or p.sweep.isChecked():
                        raise ValueError()
                    m = p.models[0]
                    count = len(m["positions"])*m["repeats"]
                    seconds = m["profile"]["cycle_end_us"]/1e6
                else:
                    count, seconds = self.count.value(), self.duration.value()
                if mode == 1:
                    try:
                        seconds = timing.replay_seconds(self.path, seconds)
                    except (OSError, ValueError, TypeError, OverflowError):
                        self.clock_label.setText("Choose a detector CSV with timestamps to estimate replay time")
                        return
                overhead = 0 if self.use_profile.isChecked() else .3+.6*count
                self.estimate = timing.Estimate(seconds*count+overhead, [])
        except ValueError:
            self.clock_label.setText("Check the profile and interval to calculate duration")
            return
        if self.estimate is None:
            self.clock_label.setText("Monitor · open-ended")
            return
        label = "Estimated replay duration" if mode == 1 else "Estimated duration"
        text = f"{label}  {timing.duration(self.estimate.total)}"
        if mode in (LIVE, STATIC):
            text += "   ·   Includes estimated homing and travel"
        if mode == LIVE:
            text += f"   ·   {len(self.estimate.homes)} re-homing pauses"
        self.clock_label.setText(text)

    def update_clock(self):
        self.active_status.setText(self.status.text())
        now = monotonic()
        elapsed = timing.duration(int(now-self.started))
        left = self.finish-now
        remaining = timing.duration(left) if left > 0 else "updating…"
        if self.estimate is None:
            remaining = "unavailable"
        self.clock_label.setText(f"Elapsed  {elapsed}   ·   Estimated left  {remaining}   {self.detail}")

    def profile_mode(self):
        mode = self.mode.currentIndex()
        if mode in (LIVE, STATIC):
            self.use_profile.setChecked(True)
        enabled = mode not in MIRION
        self.use_profile.setVisible(mode != BACKGROUND)
        self.use_profile.setEnabled(enabled)
        for w in (self.duration,self.count):
            w.setEnabled(enabled and not self.use_profile.isChecked())

    def source(self):
        mode = self.mode.currentIndex()
        self.journal_bar.setVisible(mode==2)
        self.logging_active = None
        self.launch_logger.setVisible(mode in MIRION)
        self.browse.setVisible(mode == 1)
        for w in (self.duration, self.count, self.fault):
            self.form.setRowVisible(w, mode < LIVE)
        for key, field in self.minutes.items():
            self.form.setRowVisible(field, mode == key)
        for w in (self.port, self.live_confirm, self.rehearsal, self.external):
            self.form.setRowVisible(w, mode in (LIVE, STATIC))
        self.form.setRowVisible(self.mirion_log, mode == LIVE)
        self.form.setRowVisible(self.rehome_a, mode == LIVE)
        self.form.setRowVisible(self.plan_label, mode >= LIVE)
        self.stop.setToolTip({STATIC: "End hold and return A to park after any current move",
                              BACKGROUND: "End recording and save partial data"}.get(mode,
                              "Live: finish the current trial and leave A at park"))
        self.live_confirm.setChecked(False)
        self.external.setChecked(False)  # per-run choice: never carried across modes or presets
        self.detector.clear()
        self.live.clear()
        self.next_poll = 0
        if mode == 0:
            self.detector.addItems(["SIM-01", "SIM-02"])
        elif mode == 1 and self.path:
            self.detector.addItem(self.serial)
        for w in (self.name, self.duration, self.count, self.fault):
            w.setEnabled(mode != 2)
        self.profile_mode()
        self.connection.setText(["Simulator connected", "Replay loaded" if self.path else "Choose a CSV",
                                 "Checking local backend…"][min(mode, 2)])
        self.status.setText({2: "Read-only • numeric freshness unverified",
                             LIVE: "Live · Start sweeps both rails between switches (up to 200 mm/s)",
                             STATIC: "Static · Start sweeps both rails between switches (up to 200 mm/s)",
                             BACKGROUND: "Background · no rail connection"}.get(mode, "Ready"))
        self.progress.setValue(0)
        self.selection()

    def live_plan(self):
        """Trials and minimum interval for the plan on Profile & references."""
        models = self.preview.models
        if not models:
            raise ValueError("Check the profile on Profile & references")
        minimum = live_minimum_period(models)
        trials = sum(len(m["positions"])*m["repeats"] for m in models)
        return models, minimum, trials

    def selection(self):
        mode = self.mode.currentIndex()
        ready = True
        external = self.external.isChecked() and mode in (LIVE, STATIC)
        detector_ok = external or self.detector.currentText() in self.live
        if mode == BACKGROUND:
            self.plan_label.setText("Record the selected detector only in background.csv. Check room conditions first.")
            ready = self.detector.currentText() in self.live
        if mode == STATIC:
            ready = False
            if not self.preview.models or self.preview.sweep.isChecked():
                text = "Select one valid profile and clear the sweep checkbox on Profile & references."
            else:
                m = self.preview.models[0]
                n = len(m["positions"])
                text = (f"A center {m['center']:.3f} mm · park {m['park']:.3f} mm · "
                        f"{n} B positions, once each · {n*self.minutes[STATIC].value():g} min plus motion. "
                        "PC times hold. Loss of connection can leave A at center. Stop parks A. Abort does not.")
                ready = self.live_confirm.isChecked() and detector_ok
            self.plan_label.setText(text + (EXTERNAL_NOTE if external else ""))
        if mode == LIVE:
            try:
                models, minimum, trials = self.live_plan()
                period = self.preview.period.value()
                text = (f"{trials} trials · start interval {period:g} s (live minimum {minimum:.2f} s) · "
                        f"A OUT to nominal window end {max(0, period-WINDOW_GUARD):g} s · "
                        "extra time for closing readings and repositioning")
                ready = period >= minimum
                if not ready:
                    text += " · raise Start interval on Profile & references"
            except ValueError as exc:
                text, ready = str(exc), False
            self.plan_label.setText(text + (EXTERNAL_NOTE if external else ""))
            ready = ready and self.live_confirm.isChecked() and detector_ok
        self.open_record.setEnabled(self.journal is None and self.detector.currentText() in self.live)
        self.mark_record.setEnabled(self.journal is not None)
        self.end_record.setEnabled(self.journal is not None)
        self.start.setEnabled(not self.job and mode != 2 and ready
                              and (external or bool(self.detector.currentText())))
        self.stop.setEnabled(bool(self.job))
        self.abort.setEnabled(bool(self.job))
        self.escape.setEnabled(bool(self.job))
        row = self.live.get(self.detector.currentText(), {})
        self.display(row, inspect_row(row, utc())[1] if row else [])

    def display(self, row, issues):
        for key, cell in self.cells.items():
            value = row.get(key)
            cell.setText("—" if value in (None, "") else f"{value} {row.get('u'+key[1]+key[0], '')}")
        self.quality.setText(" · ".join(issues) or ("No flags" if row else "Awaiting data"))

    def choose(self):
        path, _ = QFileDialog.getOpenFileName(self, "Detector log", str(Path.home()/"Documents"/"Mirion Data Logger"/"logs"), "CSV (*.csv)")
        if not path:
            return
        try:
            rows = historical(path)
            row = next(rows, {})
            rows.close()
            if not row.get("sn") or "d1" not in row:
                raise ValueError("Expected a Mirion detector Log_*.csv")
            self.path, self.serial = path, row["sn"]
            self.source()
            self.log.appendPlainText(path)
        except Exception as exc:
            self.log.appendPlainText(str(exc))

    def begin_live(self):
        if self.bench.link or not self.live_confirm.isChecked():
            return
        try:
            models, _, _ = self.live_plan()
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        external = self.external.isChecked()
        cfg = LiveConfig(self.name.text(), EXTERNAL if external else self.detector.currentText(),
                         self.port.text().strip().upper(),
                         self.preview.period.value(), tuple(models),
                         self.mirion_log.isChecked() and not external,
                         self.rehearsal.isChecked(), rehome_a=self.rehome_a.isChecked(), external=external)
        self.job = LiveSession(cfg, ROOT, lambda **data: self.queue.put(data))
        self.live_confirm.setChecked(False)
        self.launch()

    def running_controls(self, active):
        for control in (self.active_status, self.stop, self.abort):
            control.setVisible(active)
        self.status.setVisible(not active)
        self.start.setVisible(not active)

    def launch(self):
        self.running_controls(True)
        self.estimate_run()
        self.started = monotonic()
        self.finish = self.started + (self.estimate.total if self.estimate else 0)
        self.detail = ""
        self.results.refresh(self.job.folder)
        self.update_clock()
        self.setup.setEnabled(False)
        self.preview.setEnabled(False)
        self.use_profile.setEnabled(False)
        self.tabs.setTabEnabled(2,False)
        self.selection()
        self.progress.setValue(0)
        self.log.appendPlainText(str(self.job.folder))
        Thread(target=self.work).start()

    def begin(self):
        if self.job or self.mode.currentIndex() == 2:
            return
        mode = self.mode.currentIndex()
        if mode in self.minutes:
            self.selection()
            if self.bench.link or not self.start.isEnabled():
                return
            static = mode == STATIC
            external = static and self.external.isChecked()
            cfg = MeasurementConfig(self.name.text(), EXTERNAL if external else self.detector.currentText(),
                                    "static" if static else "background", self.minutes[mode].value()*60,
                                    self.port.text().strip().upper() if static else "",
                                    self.preview.models[0] if static else None,
                                    static and self.rehearsal.isChecked(), external)
            self.job = Measurement(cfg, ROOT, lambda **data: self.queue.put(data))
            self.live_confirm.setChecked(False)
            self.launch()
            return
        if self.mode.currentIndex() == LIVE:
            self.begin_live()
            return
        model = None
        seconds, count = self.duration.value(), self.count.value()
        if self.use_profile.isChecked():
            if self.preview.sweep.isChecked():
                self.status.setText("Use Loop preview for the sweep, or clear the sweep checkbox for a single-profile session")
                return
            model = self.preview.plot.model
            if not model:
                self.status.setText("Check profile coordinates before starting")
                return
            seconds = model["profile"]["cycle_end_us"]/1e6
            count = model["repeats"]*len(model["positions"])
        cfg = Config(self.name.text(), self.detector.currentText(), seconds,
                     count, self.path if self.mode.currentIndex() else "", self.fault.isChecked(),model)
        self.job = Experiment(cfg, SimulatedMotion(cfg.fault), ROOT, lambda **data: self.queue.put(data))
        self.launch()

    def work(self):
        try:
            status = self.job.execute()
        except Exception as exc:
            status = f"Failed • {exc}"
        self.queue.put(dict(done=status))

    def cancel(self, abort):
        if self.job:
            (self.job.abort if abort else self.job.stop).set()
            self.stop.setEnabled(False)
            self.status.setText("Aborting…" if abort else "Stopping…")

    def open_journal(self):
        if self.journal or self.job or self.bench.link:
            return
        try:
            self.journal = Journal(ROOT,self.detector.currentText(),self.preview.models,
                                   self.preview.period.value())
        except (ValueError,OSError) as exc:
            self.status.setText(str(exc))
            return
        self.log.appendPlainText(str(self.journal.folder))
        self.setup.setEnabled(False)
        self.tabs.setTabEnabled(1,False)
        self.tabs.setTabEnabled(2,False)
        self.status.setText(self.journal.description)
        self.progress.setValue(0)
        self.selection()
        self.journal_event("snapshot")

    def journal_event(self,event):
        journal = self.journal
        if journal is None:
            return
        row = self.live.get(journal.detector)
        try:
            if event=="snapshot":
                journal.record("snapshot",row,self.logging_active)
                return
            if event=="close":
                journal.end(row,self.logging_active)
            else:
                flags = journal.mark(row,self.logging_active)
                self.log.appendPlainText(f"{utc():%H:%M:%S} UTC · {self.mark_record.text()} · "
                                         +(", ".join(flags) or "saved"))
        except (OSError,ValueError) as exc:
            self.log.appendPlainText(f"Journal write failed · {exc}")
            self.status.setText("Journal interrupted · check session files")
            journal.closed = True
        else:
            self.status.setText(journal.description)
        self.progress.setValue(int(100*journal.index/len(journal.schedule)))
        if journal.closed:
            self.journal = None
            self.setup.setEnabled(True)
            self.tabs.setTabEnabled(1,True)
            self.tabs.setTabEnabled(2,True)
        self.mark_record.setText("Mark trial end" if self.journal and journal.active else "Mark trial start")
        self.selection()

    def open_mirion(self):
        launcher = Path(os.environ["LOCALAPPDATA"]) / "Programs/MirionDataLogger/Start Mirion Data Logger.bat"
        try:
            os.startfile(str(launcher))
        except OSError as exc:
            self.log.appendPlainText(str(exc))

    def poll(self):
        try:
            health = self.api.get("health")
            snapshot = self.api.get("snapshot")
            rows = snapshot["display_payloads"]
            live = {str(r["sn"])+" / "+str(r.get("iface", "")): r for r in rows if r.get("sn")}
            state = "Connected • logging " + ("active" if health["logging_active"] else "idle")
            for address, info in snapshot.get("interface_status", {}).items():
                state += f"\n{info.get('label', '')} {address}  ·  {info.get('data_state', '?')}"
            self.queue.put(dict(live=live,logging_active=health["logging_active"],
                                state=state if live else state+" • no detectors"))
        except ConnectionError as exc:
            self.queue.put(dict(live={}, state=str(exc)))
        except Exception as exc:
            self.queue.put(dict(live={}, state="Mirion backend unavailable on localhost:8765. Open Mirion Data Logger.\n"+str(exc)[:85]))

    def tick(self):
        editable = not (self.job or self.journal or self.bench.link)
        self.save_plan.setEnabled(editable)
        self.load_plan.setEnabled(editable)
        if self.job:
            self.update_clock()
            if self.tabs.currentIndex() == 3 and monotonic() >= self.results_due:
                self.results_due = monotonic()+2
                self.results.refresh(self.job.folder)
        else:
            self.estimate_run()
        self.tabs.setTabEnabled(0,self.bench.link is None)
        self.tabs.setTabEnabled(1,self.bench.link is None and self.journal is None)
        if self.mode.currentIndex() in MIRION and not self.polling and monotonic() >= self.next_poll:
            self.polling = True
            Thread(target=self.poll, daemon=True).start()
        while True:
            try:
                data = self.queue.get_nowait()
            except Empty:
                break
            if "live" in data:
                self.polling = False
                self.next_poll = monotonic()+1
                if self.mode.currentIndex() in MIRION:
                    old = self.detector.currentText()
                    self.live = data["live"]
                    self.logging_active = data.get("logging_active")
                    self.detector.clear()
                    if self.journal:
                        self.detector.addItem(self.journal.detector)
                    elif self.job and self.mode.currentIndex() >= LIVE:
                        self.detector.addItem(self.job.cfg.detector)
                    else:
                        self.detector.addItems(sorted(self.live))
                        if old and old not in self.live:
                            self.detector.addItem(old)
                        self.detector.setCurrentText(old)
                    self.connection.setText(data["state"])
                    self.selection()
                    self.journal_event("snapshot")
            elif "done" in data:
                self.running_controls(False)
                self.results.refresh(self.job.folder)
                self.log.appendPlainText("Elapsed "+timing.duration(monotonic()-self.started))
                if data["done"].startswith("Complete"):
                    self.progress.setValue(100)
                self.estimate_key = None
                self.status.setText(data["done"])
                self.log.appendPlainText(data["done"])
                self.job = None
                self.preview.setEnabled(True)
                self.tabs.setTabEnabled(2,True)
                self.profile_mode()
                self.setup.setEnabled(True)
                self.selection()
            elif "milestone" in data:
                index = data["milestone"]
                if self.estimate and index < len(self.estimate.starts):
                    self.finish = monotonic()+data["starts_in"]+self.estimate.total-self.estimate.starts[index]
                    kind = "Trial" if self.mode.currentIndex() == LIVE else "Position"
                    if data["b_mm"] is not None:
                        self.detail = f"·   {kind} {index+1}/{len(self.estimate.starts)}   ·   B {data['b_mm']:.3f} mm"
                    if "repeat" in data:
                        self.detail += f"   ·   Repeat {data['repeat']}"
                        upcoming = next((n for n in self.estimate.homes if n > index), None)
                        if upcoming:
                            self.detail += f"   ·   Re-home after trial {upcoming}"
            elif "message" in data:
                self.log.appendPlainText(f"{utc():%H:%M:%S} UTC   {data['message']}")
                self.status.setText(data["message"])
            elif "session" in data:
                self.log.appendPlainText(f"{utc():%H:%M:%S} UTC   {data['session']}")
                self.status.setText(data["session"])
                self.progress.setValue(int(100*data["fraction"]))
            else:
                self.display(data["row"], data["issues"])
                cfg = self.job.cfg
                fraction = min(1, data["elapsed"]/cfg.seconds)
                self.progress.setValue(int(100*(data["run"]-1+fraction)/cfg.repetitions))
                self.status.setText(f"Run {data['run']} of {cfg.repetitions}   •   {data['elapsed']:.2f} s")
                if cfg.preview:
                    self.preview.plot.cursor = data["elapsed"]
                    self.preview.plot.update()

    def closeEvent(self, event):
        if self.job:
            event.ignore()
            self.status.setText("Stop or abort the session before closing")
        else:
            self.journal_event("close")
            self.bench.close_link()
            event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = Window()
    window.show()
    sys.exit(app.exec())
