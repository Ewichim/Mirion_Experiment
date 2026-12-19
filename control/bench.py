"""Manual inert bench and low-speed repeatability cycles."""
from datetime import datetime, timezone
from time import monotonic
import re
import serial
from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import (QCheckBox, QDoubleSpinBox, QHBoxLayout, QSpinBox,
    QLabel, QLineEdit, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget)
from preview import coordinate
from profiles import B_RUN_SPEED, LIMIT, bounded, envelope, shuttle_period

EXTENDED = ("4","5","6")  # hold-to-move, span measurement, ramps above 17 mm/s
SPEEDS = ("3",*EXTENDED)  # per-command speeds
STATUS = re.compile(r"BENCH([1-6]) (\d+) (IDLE|BUSY) (\?|\d+\.\d+) ([01]{2}) (\?|\d+\.\d+) ([01]{2})")


class Bench(QWidget):
    def __init__(self, root, preview):
        super().__init__()
        self.root = root
        self.preview = preview
        self.link = self.file = None
        self.buffer = b""
        self.verified = False
        self.idle = False
        self.sequence = None
        self.version = None
        self.positions = {}
        self.last_estimate = {}
        self.spans = {}
        self.held = None
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("INERT LOAD ONLY   ·   Estimated positions"))
        self.confirm = QCheckBox("Source removed, area clear, independent stop available, switches checked")
        layout.addWidget(self.confirm)
        bar = QHBoxLayout()
        layout.addLayout(bar)
        self.port = QLineEdit("COM7")
        self.connect = QPushButton("Connect")
        self.connect.clicked.connect(self.toggle)
        self.abort = QPushButton("Abort · Esc")
        self.abort.setShortcut("Esc")
        self.abort.setObjectName("abort")
        self.abort.clicked.connect(lambda:self.send("X"))
        for w in (self.port,self.connect,self.abort):
            bar.addWidget(w)
        self.status = QLabel("Disconnected")
        layout.addWidget(self.status)
        self.travel = QLabel()
        layout.addWidget(self.travel)
        hold = QHBoxLayout()
        layout.addLayout(hold)
        hold.addWidget(QLabel("Before home · hold to move"))
        self.hold_buttons = {}
        for key in ("A-","A+","B-","B+"):
            button = QPushButton(key)
            button.setFocusPolicy(Qt.NoFocus)
            button.pressed.connect(lambda k=key:self.begin_hold(k))
            button.released.connect(self.end_hold)
            self.hold_buttons[key] = button
            hold.addWidget(button)
        layout.addWidget(QLabel("Limits LOW / HIGH · 1 = pressed or open circuit"))
        self.controls = QWidget()
        layout.addWidget(self.controls)
        rows = QVBoxLayout(self.controls)
        self.jog = QDoubleSpinBox()
        self.jog.setRange(.05,1000)
        self.jog.setKeyboardTracking(False)
        self.jog.setValue(1)
        self.jog.setSuffix(" mm jog")
        manual = QHBoxLayout()
        rows.addLayout(manual)
        manual.addWidget(self.jog)
        self.custom = {}
        self.manual_speed = {}
        for axis in "AB":
            toggle = QCheckBox(f"Custom {axis} jog / Go")
            speed = QSpinBox()
            speed.setRange(5,17)
            speed.setKeyboardTracking(False)
            speed.setValue(10)
            speed.setSuffix(" mm/s")
            speed.setEnabled(False)
            toggle.toggled.connect(speed.setEnabled)
            self.custom[axis] = toggle
            self.manual_speed[axis] = speed
            manual.addWidget(toggle)
            manual.addWidget(speed)
        load = QPushButton("Copy A test start and B reference to targets · no move")
        rows.addWidget(load)
        load.clicked.connect(lambda: self.targets["A"].setValue(preview.start.value()))
        load.clicked.connect(lambda: self.targets["B"].setValue(preview.ref.value()))
        self.targets = {}
        self.measure = QCheckBox("Home also measures full span · ends near HIGH")
        rows.addWidget(self.measure)
        for axis in "AB":
            row = QHBoxLayout()
            rows.addLayout(row)
            row.addWidget(QLabel("Rail "+axis))
            self.targets[axis] = coordinate(axis, 447.69 if axis=="A" else 469.15)
            for title,cmd in [("Home","H"),("Recover","R"),("−","-"),("+","+"),("Go","G")]:
                if cmd=="G":
                    row.addWidget(self.targets[axis])
                button = QPushButton(title)
                button.clicked.connect(lambda checked=False,a=axis,c=cmd:self.manual(a,c))
                row.addWidget(button)
            mark = QPushButton("Set A centre" if axis=="A" else "Set B minimum")
            mark.clicked.connect(lambda checked=False,a=axis:self.capture(a))
            row.addWidget(mark)
        self.loop_panel = QWidget()
        rows.addWidget(self.loop_panel)
        panel = QVBoxLayout(self.loop_panel)
        panel.addWidget(QLabel("Inert shuttle · A moves to its Go target and back"))
        settings = QHBoxLayout()
        panel.addLayout(settings)
        self.speed = QSpinBox()
        self.speed.setRange(5,17)
        self.speed.setKeyboardTracking(False)
        self.speed.setValue(10)
        self.interval = QDoubleSpinBox()
        self.interval.setRange(1,86400)
        self.interval.setValue(60)
        self.repeats = QSpinBox()
        self.repeats.setRange(1,1000)
        self.stops = QLineEdit()
        self.stops.setPlaceholderText("Blank holds B")
        self.b_label = QLabel("B stops (mm)")
        for label,field in [("A mm/s",self.speed),("Period s",self.interval),
                            ("Repeats",self.repeats)]:
            settings.addWidget(QLabel(label))
            settings.addWidget(field)
        settings.addWidget(self.b_label)
        settings.addWidget(self.stops)
        self.relative = QCheckBox("B distances from saved minimum (uses Profile direction)")
        panel.addWidget(self.relative)
        self.limits = QLabel()
        self.limits.setWordWrap(True)
        panel.addWidget(self.limits)
        for field in (self.targets["A"],self.speed,self.repeats,self.interval):
            field.valueChanged.connect(self.show_range)
        self.stops.textChanged.connect(self.show_range)
        self.relative.toggled.connect(self.show_range)
        start = QPushButton("Start inert shuttle")
        start.clicked.connect(self.start_loop)
        panel.addWidget(start)
        self.progress = QLabel()
        for label in (self.progress,self.status,self.travel):
            label.setWordWrap(True)
        layout.addWidget(self.progress)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(300)
        layout.addWidget(self.log)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(50)
        self.confirm.toggled.connect(self.update_controls)
        self.update_controls()

    def begin_hold(self,key):
        if self.held or not self.idle or self.version not in EXTENDED or self.positions.get(key[0]) is not None:
            return
        self.held = key
        self.send("U"+key)

    def end_hold(self):
        if self.held:
            self.held = None
            if self.link:
                try:
                    self.link.write(b"STOP\n")
                except OSError as exc:
                    self.close_link(str(exc))
            self.update_controls()

    def hideEvent(self,event):
        self.end_hold()
        super().hideEvent(event)

    def manual(self,axis,cmd):
        if cmd=="H" and self.version in EXTENDED and self.measure.isChecked():
            cmd="M"
        if self.version in EXTENDED and cmd in ("G","+","-"):
            current = self.positions.get(axis)
            if current is None:
                self.progress.setText("Use the hold buttons before homing")
                return
            destination = self.targets[axis].value() if cmd=="G" else current + (1 if cmd=="+" else -1)*self.jog.value()
            maximum = min(LIMIT[axis],self.spans.get(axis,1000)-5)
            if not 5<=destination<=maximum:
                self.progress.setText(f"Blocked · {axis} target {destination:.3f} mm exceeds 5 to {maximum:.3f} mm")
                return
            self.progress.clear()
        if cmd=="G":
            text = f"{axis} {self.targets[axis].value():.3f}"
        elif cmd in "+-":
            text = f"J{axis} {cmd}{self.jog.value():.3f}"
        else:
            text = cmd+axis
        if cmd in ("G","+","-") and self.version in SPEEDS and self.custom[axis].isChecked():
            text += f" {self.manual_speed[axis].value()}"
        self.send(text)

    @property
    def b_run_speed(self):
        return B_RUN_SPEED if self.version in SPEEDS else 5

    def update_controls(self):
        self.confirm.setEnabled(self.link is None)
        self.port.setEnabled(self.link is None)
        self.connect.setEnabled(self.confirm.isChecked())
        self.connect.setText("Disconnect" if self.link else "Connect")
        self.controls.setEnabled(self.verified and self.idle and self.sequence is None)
        self.loop_panel.setEnabled(self.version in ("2",*SPEEDS))
        self.measure.setEnabled(self.version in EXTENDED)
        for key,button in self.hold_buttons.items():
            button.setEnabled(self.held==key or (self.version in EXTENDED and self.idle and not self.held
                              and self.sequence is None and self.positions.get(key[0]) is None))
        self.travel.setText("    |    ".join(
            f"{a} span {self.spans.get(a,LIMIT[a]+5):.3f} mm ({'measured' if a in self.spans else 'configured'})"
            f" · max {min(LIMIT[a],self.spans.get(a,1000)-5):.3f}" for a in "AB"))
        maximum = 200 if self.version in EXTENDED else 17
        if self.speed.maximum()!=maximum:
            self.speed.setMaximum(maximum)
        self.b_label.setText(f"B stops (mm) at {self.b_run_speed} mm/s")
        for axis,toggle in self.custom.items():
            toggle.setEnabled(self.version in SPEEDS)
            if self.manual_speed[axis].maximum()!=maximum:
                self.manual_speed[axis].setMaximum(maximum)
            self.manual_speed[axis].setEnabled(self.version in SPEEDS and toggle.isChecked())
        self.abort.setEnabled(self.verified)

    def record(self,text):
        stamp = datetime.now(timezone.utc).isoformat()
        self.log.appendPlainText(stamp[11:23]+"  "+text)
        if self.file:
            print(stamp,text,file=self.file,flush=True)

    def toggle(self):
        if self.link:
            self.close_link()
            return
        try:
            port = self.port.text().strip().upper()
            if not re.fullmatch(r"COM[1-9]\d*",port):
                raise ValueError("Expected a Windows COM port")
            self.root.mkdir(parents=True,exist_ok=True)
            self.file = (self.root / f"bench_{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}.log").open("x")
            self.link = serial.Serial(port,115200,timeout=0,write_timeout=.15)
            self.buffer = b""
            self.deadline = monotonic()+6
            self.ping = monotonic()+1.8
            self.status.setText("Waiting for bench firmware")
            self.record("Opened "+port)
            self.update_controls()
        except Exception as exc:
            self.close_link(str(exc))

    def close_link(self,reason="Disconnected"):
        interrupted = self.link and self.verified and (not self.idle or self.sequence is not None)
        self.held = None
        self.spans.clear()
        self.sequence = None
        if interrupted:
            self.show_interruption(reason)
        self.version = None
        self.positions.clear()
        self.last_estimate.clear()
        if self.link:
            try:
                if self.verified:
                    self.link.write(b"X\n")
            except OSError:
                pass
            finally:
                self.link.close()
        if self.file:
            try:
                self.record(reason)
                self.file.close()
            except OSError:
                pass
        self.link = self.file = None
        self.idle = self.verified = False
        self.confirm.setChecked(False)
        self.status.setText(reason+" · positions unknown")
        self.update_controls()

    def show_interruption(self,reason):
        previous = " · ".join(f"{axis} {self.last_estimate.get(axis,'?')} mm" for axis in "AB")
        self.progress.setText(f"{reason} · Last reported, unverified: {previous} · No automatic return")

    def send(self,text):
        if text=="X":
            self.held = None
            self.sequence = None
            self.show_interruption("Stop requested")
        if not self.verified or (not self.idle and text!="X"):
            return
        try:
            self.idle = False
            self.update_controls()
            self.link.write((text+"\n").encode())
            self.record("> "+text)
        except OSError as exc:
            self.close_link(str(exc))

    def capture(self,axis):
        value = self.positions.get(axis)
        if value is None or not self.idle:
            self.progress.setText("Home the axis and wait for IDLE")
            return
        field = self.preview.center if axis=="A" else self.preview.ref
        field.setValue(value)
        self.preview.save()
        self.progress.setText(f"{axis} reference {value:.3f} mm · {self.preview.message.text()}")
        self.show_range()

    def show_range(self):
        try:
            self.parameters()
        except ValueError as exc:
            self.limits.setText(str(exc))

    def parameters(self):
        stops = []
        base = self.preview.ref.value() if self.relative.isChecked() else 0
        direction = -1 if self.relative.isChecked() and self.preview.reverse_b.isChecked() else 1
        if self.stops.text().strip():
            for token in self.stops.text().split(","):
                distance = float(token)
                if self.relative.isChecked() and distance<0:
                    raise ValueError("Use positive distances or zero from B minimum")
                stops.append(bounded("B",base+direction*distance))
        origin = self.positions.get("A")
        current_b = self.positions.get("B")
        if origin is None or (stops and current_b is None):
            raise ValueError("Home the moving axes first")
        end = self.targets["A"].value()
        speed = self.speed.value()
        if abs(origin-end)<0.1 or max(1,len(stops))*self.repeats.value()>10000:
            raise ValueError("Choose at least 0.1 mm travel and at most 10,000 cycles")
        if end>self.spans.get("A",1000)-5 or any(b>self.spans.get("B",1000)-5 for b in stops):
            raise ValueError("Target exceeds measured span with 5 mm margin")
        minimum = shuttle_period(abs(origin-end),speed,stops,self.b_run_speed)
        b_path = ([] if current_b is None else [current_b])+stops
        self.limits.setText(envelope([origin,end],b_path)+f" · minimum {minimum:.2f} s")
        return origin,end,speed,stops or [None],minimum

    def start_loop(self):
        try:
            origin,end,speed,stops,minimum = self.parameters()
            if self.interval.value() < minimum:
                raise ValueError(f"Increase period to at least {minimum:.2f} s")
        except ValueError as exc:
            self.progress.setText(str(exc))
            return
        self.sequence = self.moves(origin,end,speed,stops)
        self.expected = None
        self.due = monotonic()
        self.update_controls()

    def moves(self,origin,end,speed,stops):
        deadline = None
        for index,stop in enumerate(stops,1):
            if stop is not None:
                yield "B",stop,f" {B_RUN_SPEED}" if self.version in SPEEDS else "",0
            for trial in range(1,self.repeats.value()+1):
                if deadline is None:
                    deadline = monotonic()
                else:
                    yield None,None,"",deadline
                deadline += self.interval.value()
                self.progress.setText(f"Position {index}/{len(stops)} · cycle {trial}/{self.repeats.value()} · A start {origin:.3f} mm")
                yield "A",end,f" {speed}",0
                yield "A",origin,f" {speed}",0

    def advance(self,now):
        if self.sequence is None or not self.idle or now<self.due:
            return
        if self.expected:
            if not self.done:
                if now>self.ack_deadline:
                    self.send("X")
                return
            axis,target = self.expected
            actual = self.positions[axis]
            if actual is None or abs(actual-target)>.045:
                self.send("X")
                return
            self.expected = None
        try:
            axis,target,suffix,due = next(self.sequence)
        except StopIteration:
            self.sequence = None
            self.progress.setText("Inert shuttle complete")
            self.update_controls()
            return
        if axis is None:
            if due<now:
                self.sequence = None
                self.progress.setText("Period exceeded · stopped at start")
                self.update_controls()
            self.due = due
            return
        self.expected = axis,target
        self.done = False
        self.ack_deadline = now+2
        self.send(f"{axis} {target:.3f}{suffix}")

    def poll(self):
        if not self.link:
            return
        try:
            now = monotonic()
            if now > self.deadline:
                self.close_link("No valid status")
                return
            if now >= self.ping:
                self.link.write(b"S\n")
                self.ping = now+.35
            if self.held:
                if self.hold_buttons[self.held].isDown() and self.window().isActiveWindow():
                    self.link.write(b"K\n")
                else:
                    self.end_hold()
            self.buffer += self.link.read(1024)
            while b"\n" in self.buffer:
                row,self.buffer = self.buffer.split(b"\n",1)
                text = row.decode("ascii",errors="replace").strip()
                self.record(text)
                span = re.fullmatch(r"SPAN ([AB]) (\d+)",text)
                if span:
                    self.spans[span[1]] = int(span[2])*70/1600
                if text.startswith(("FAULT","ERR")):
                    self.held = None
                    self.show_interruption(text)
                    self.command_error = text
                    if self.sequence is not None:
                        self.sequence = None
                        if text.startswith("ERR"):
                            self.send("X")
                            self.show_interruption(text)
                elif text=="DONE":
                    self.done = True
                match = STATUS.fullmatch(text)
                if match:
                    version,stamp,state,a,la,b,lb = match.groups()
                    changed = self.version is not None and self.version!=version
                    self.version = version
                    self.ping = min(self.ping,now+.35)
                    self.positions = {axis:None if value=="?" else float(value) for axis,value in zip("AB",(a,b))}
                    self.last_estimate.update({axis:value for axis,value in self.positions.items() if value is not None})
                    if self.sequence is not None and (changed or version=="1" or la+lb!="0000" or a=="?"):
                        self.send("X")
                    self.verified = True
                    self.deadline = now+1.2
                    self.idle = state=="IDLE"
                    if self.idle and self.sequence is None:
                        self.show_range()
                    hint = " · upload BENCH6 for extended controls" if version not in EXTENDED else ""
                    self.status.setText(f"{state}    A {a} mm  [{la}]     B {b} mm  [{lb}]     Board {stamp} ms"+hint)
                    self.update_controls()
            if len(self.buffer)>2048:
                self.close_link("Invalid data")
            self.advance(now)
        except OSError as exc:
            self.close_link(str(exc))
