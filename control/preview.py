"""Profile editor and offline timeline."""
import json
from pathlib import Path
from time import monotonic
from PySide6.QtCore import QPointF, QTimer
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
    QFormLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSpinBox, QVBoxLayout, QWidget)
from profiles import (B_RUN_SPEED, DEFAULT, LABEL, LIMIT, envelope, live_minimum_period, minimum_period,
                      plan, position, read, sweep_models, sweep_schedule,
                      SWEEP_DEFAULT, pulse_plan, sweep_trials)

SETTINGS = Path(__file__).with_name("references.json")


def coordinate(axis, initial):
    field = QDoubleSpinBox()
    field.setDecimals(3)
    field.setRange(5, LIMIT[axis])
    field.setValue(initial)
    field.setSuffix(" mm")
    return field


class Plot(QWidget):
    model = None
    cursor = None

    def paintEvent(self, event):
        if not self.model:
            return
        m = self.model
        p = m["profile"]
        end = p["cycle_end_us"]/1e6
        w, h = self.width()-96, self.height()-96
        def x(t):
            return 72+w*t/end
        def y(mm):
            return 44+h*(1-(mm-5)/(LIMIT["A"]-5))
        g = QPainter(self)
        g.setRenderHint(QPainter.Antialiasing)
        g.fillRect(72,44,w,h,QColor("white"))
        g.fillRect(int(x(p["gate_start_us"]/1e6)),44,int(w*p["pulse_ms"]/1000/end),h,QColor("#d1f1e9"))
        g.drawText(12,22,"A position (mm)    /    shaded measurement window")
        for mm in (5, 225, 450, 675, 890):
            g.setPen(QColor("#d4dfea"))
            g.drawLine(QPointF(72,y(mm)), QPointF(72+w,y(mm)))
            g.setPen(QColor("#405971"))
            g.drawText(20,int(y(mm))+5,str(mm))
        for i in range(5):
            t = end*i/4
            g.drawText(int(x(t))-14,60+h,f"{t:.2f}")
        g.drawText(72,87+h,"Cycle time (s)")
        path = QPainterPath(QPointF(x(0),y(m["park"])))
        for i in range(1,501):
            t = end*i/500
            path.lineTo(x(t),y(position(m,t)))
        g.setPen(QPen(QColor("#00756d"),3))
        g.drawPath(path)
        if self.cursor is not None:
            t = min(self.cursor,end)
            g.setPen(QPen(QColor("#a63241"),2))
            g.drawLine(QPointF(x(t),44),QPointF(x(t),44+h))
        g.end()


class Preview(QWidget):
    def __init__(self):
        super().__init__()
        layout = QHBoxLayout(self)
        form = QFormLayout()
        layout.addLayout(form)
        right = QVBoxLayout()
        layout.addLayout(right,1)
        self.choice = QComboBox()
        self.center = coordinate("A",447.69)
        self.start = coordinate("A",447.69)
        self.park = coordinate("A",67.69)
        self.ref = coordinate("B",469.15)
        self.reverse = QCheckBox("Reverse model Y on A")
        self.reverse_b = QCheckBox("B distance increases toward LOW")
        self.auto = QCheckBox("Derive park from stroke")
        self.auto.setChecked(True)
        self.offsets = QLineEdit("0")
        self.repeat = QSpinBox()
        self.repeat.setRange(1,10000)
        self.plot = Plot()
        self.plot.setMinimumSize(340,235)
        self.info = QLabel()
        self.info.setWordWrap(True)
        self.message = QLabel()
        self.message.setWordWrap(True)
        load = QPushButton("Import setup folder")
        save = QPushButton("Save references")
        load.clicked.connect(self.choose)
        save.clicked.connect(self.save)
        self.fields = dict(center=self.center, start=self.start, park=self.park, ref=self.ref)
        form.addRow(load)
        for label, widget in [("Profile", self.choice),("A test start",self.start),
                ("A centerline",self.center),("",self.reverse),("",self.auto),
                ("A park",self.park),("B minimum",self.ref),("",self.reverse_b),("B distances (mm)",self.offsets),
                ("Trials per position",self.repeat)]:
            form.addRow(label,widget)
        form.addRow(save)
        right.addWidget(QLabel("OFFLINE   /   Enter B offsets separated by commas"))
        right.addWidget(self.plot,1)
        right.addWidget(self.info)
        self.range_label = QLabel()
        self.range_label.setWordWrap(True)
        right.addWidget(self.range_label)
        playback = QHBoxLayout()
        right.addLayout(playback)
        self.period = QDoubleSpinBox()
        self.period.setRange(.1,86400)
        self.period.setValue(15)
        self.period.setSuffix(" s")
        self.play = QPushButton("Loop preview")
        self.sweep = QCheckBox("Sweep pulse lengths at each B distance (s)")
        self.pulses = QLineEdit(SWEEP_DEFAULT)
        self.pulses.setToolTip("Whole seconds 1–10, comma separated. Each B distance runs every pulse length, shortest first.\n"
                               "Add xN for a different number of repeats, e.g. 1x12, 2x10, 3x8, 4, 7x5, 10x5.\n"
                               "A length without xN uses Trials per position. Repeats are saved in config.json and plan.csv.")
        sweep_row = QHBoxLayout()
        sweep_row.addWidget(self.sweep)
        sweep_row.addWidget(self.pulses,1)
        right.addLayout(sweep_row)
        playback.addWidget(QLabel("Start interval"))
        playback.addWidget(self.period)
        playback.addWidget(self.play)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.frame)
        self.play.clicked.connect(self.toggle_play)
        self.period.valueChanged.connect(self.refresh)
        self.sweep.toggled.connect(self.refresh)
        self.pulses.textChanged.connect(self.refresh)
        right.addWidget(self.message)
        self.profiles = {}
        self.load(DEFAULT)
        try:
            if SETTINGS.exists():
                data = json.loads(SETTINGS.read_text())
                for k,w in self.fields.items():
                    w.setValue(float(data[k]))
                self.reverse.setChecked(bool(data["reverse"]))
                self.reverse_b.setChecked(bool(data.get("reverse_b",False)))
                self.auto.setChecked(bool(data["auto"]))
        except Exception as exc:
            self.message.setText(f"Check saved references · {exc}")
        for w in [*self.fields.values(), self.repeat]:
            w.valueChanged.connect(self.refresh)
        self.choice.currentIndexChanged.connect(self.refresh)
        self.offsets.textChanged.connect(self.refresh)
        self.auto.toggled.connect(self.refresh)
        self.reverse.toggled.connect(self.refresh)
        self.reverse_b.toggled.connect(self.refresh)
        self.refresh()

    def save(self):
        try:
            data = {k:w.value() for k,w in self.fields.items()}
            data.update(reverse=self.reverse.isChecked(),reverse_b=self.reverse_b.isChecked(),auto=self.auto.isChecked())
            SETTINGS.write_text(json.dumps(data,indent=2))
            self.message.setText("Saved locally · no movement")
        except OSError as exc:
            self.message.setText(str(exc))

    def choose(self):
        folder = QFileDialog.getExistingDirectory(self,"Folder with motion_patterns.csv and motion_phases.csv")
        if folder:
            self.load(folder)

    def load(self,folder):
        try:
            profiles = read(folder)
        except Exception as exc:
            self.message.setText(f"Import failed · {exc}")
            return
        self.set_profiles(folder, profiles)

    def set_profiles(self, folder, profiles):
        self.folder = Path(folder).resolve()
        self.profiles = profiles
        self.choice.clear()
        for key in sorted(profiles):
            self.choice.addItem(f"{LABEL[key[0]]}  /  {key[1]//1000} s",key)
        self.message.setText(str(folder))
        self.refresh()

    def stop_playback(self):
        self.timer.stop()
        self.play.setText("Loop preview")
        if getattr(self,"models",None):
            self.plot.model = self.models[0]
            self.plot.cursor = None
            self.plot.update()

    def toggle_play(self):
        if self.timer.isActive():
            self.stop_playback()
            return
        model = self.plot.model
        if not model:
            return
        try:
            self.schedule = sweep_schedule(self.models,self.period.value())
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.epoch = monotonic()+abs(model["positions"][0]-model["reference"])/B_RUN_SPEED
        self.play.setText("Stop preview")
        self.timer.start(40)
        self.frame()

    def frame(self):
        m = self.plot.model
        active = monotonic()-self.epoch
        if active < 0:
            target = m["positions"][0]
            b = target + (B_RUN_SPEED if target>m["reference"] else -B_RUN_SPEED)*active
            self.message.setText(f"Virtual B moving · {b:.2f} mm")
            return
        period = self.period.value()
        index = min(int(active/period),len(self.schedule)-1)
        start,target,trial,m = self.schedule[index]
        self.plot.model = m
        cycle = m["profile"]["cycle_end_us"]/1e6
        cursor = min(active-start,cycle)
        if cursor>=cycle and index+1<len(self.schedule):
            delta = self.schedule[index+1][1]-target
            target += min(abs(delta),B_RUN_SPEED*(active-start-cycle))*(1 if delta>0 else -1)
        self.plot.cursor = cursor
        self.plot.update()
        self.message.setText(f"{m['profile']['pulse_ms']//1000} s · Virtual A {position(m,cursor):.2f} mm · B {target:.2f} mm · repeat {trial}/{m['repeats']}")
        if index==len(self.schedule)-1 and cursor>=cycle:
            self.stop_playback()
            self.message.setText("Preview complete")

    def refresh(self):
        self.stop_playback()
        self.plot.cursor = None
        self.park.setEnabled(not self.auto.isChecked())
        self.plot.model = None
        self.models = []
        self.range_label.clear()
        try:
            p = self.profiles[self.choice.currentData()]
            if self.sweep.isChecked() and not self.auto.isChecked():
                raise ValueError("Enable Derive park from stroke for a sweep")
            m = plan(p,self.center.value(),-1 if self.reverse.isChecked() else 1,
                     self.start.value(),self.ref.value(),self.distances(),
                     self.repeat.value(),None if self.auto.isChecked() else self.park.value())
            if self.auto.isChecked():
                self.park.blockSignals(True)
                self.park.setValue(m["park"])
                self.park.blockSignals(False)
            self.models = (sweep_models(self.profiles,m,pulse_plan(self.pulses.text(),m["repeats"]))
                           if self.sweep.isChecked() else [m])
            self.plot.model = self.models[0]
            minimum = minimum_period(max(x["profile"]["cycle_end_us"] for x in self.models)/1e6,m["positions"])
            self.range_label.setText(envelope([m["start"],m["center"],*(x["park"] for x in self.models)],[m["reference"],*m["positions"]])
                                     +f"\nPreview minimum {minimum:.2f} s · Live minimum {live_minimum_period(self.models):.2f} s plus measurement/repositioning pauses")
            if self.sweep.isChecked():
                counts = {x["repeats"] for x in self.models}
                if len(counts) == 1:
                    pulses = ", ".join(f"{x['profile']['pulse_ms']//1000}" for x in self.models)
                    text = f"{pulses} s in order · {counts.pop()} repeats each"
                else:
                    text = ", ".join(f"{x['profile']['pulse_ms']//1000} s ×{x['repeats']}" for x in self.models)
                    text += " in order · repeats per B distance"
                self.info.setText(f"{text} · {sweep_trials(self.models)} trials")
                self.plot.update()
                return
            self.info.setText(f"Park {m['park']:.3f} → center {m['center']:.3f} → park  ·  "
                f"hold {p['hold_ms']:g} ms  ·  cycle {p['cycle_end_us']/1e6:.4f} s\n"
                f"{p['peak_speed_mm_s']:.2f} mm/s peak  ·  {p['acceleration_mm_s2']:g} mm/s²  ·  "
                f"{len(m['positions'])*m['repeats']} trials")
        except (KeyError, ValueError, TypeError) as exc:
            self.info.setText(f"Preview unavailable · {exc}")
        self.plot.update()

    def distances(self):
        sign = -1 if self.reverse_b.isChecked() else 1
        return [sign*float(x) for x in self.offsets.text().split(",")]
