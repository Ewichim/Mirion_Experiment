"""Read-only display of the current session summary."""
import csv
from math import isfinite

from PySide6.QtCore import Qt, QAbstractTableModel, QPointF, QRectF
from PySide6.QtGui import QColor, QPainter
from PySide6.QtWidgets import (QWidget, QComboBox, QHBoxLayout, QLabel, QTableView,
                               QVBoxLayout, QHeaderView)


class Summary(QAbstractTableModel):
    rows = []
    keys = []

    def rowCount(self, parent=None):
        return len(self.rows)

    def columnCount(self, parent=None):
        return len(self.keys)

    def data(self, index, role):
        row = self.rows[index.row()]
        if role in (Qt.DisplayRole, Qt.ToolTipRole):
            return row.get(self.keys[index.column()], "")
        if role == Qt.ForegroundRole and row.get("flags"):
            return QColor("#9d480d")

    def headerData(self, section, orientation, role):
        if role == Qt.DisplayRole:
            return self.keys[section] if orientation == Qt.Horizontal else str(section+1)


class Scatter(QWidget):
    points = []
    selected = -1

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("white"))
        painter.setRenderHint(QPainter.Antialiasing)
        if not self.points:
            painter.drawText(self.rect(), Qt.AlignCenter, "Waiting for measurements")
            return
        left, top, width, height = 115, 22, self.width()-175, self.height()-62
        xs, ys, _, _ = zip(*self.points)
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(0, min(ys)), max(ys)
        if y0 == y1:
            y1 = y0+1
        for i in range(5):
            y = top+height*i/4
            painter.setPen(QColor("#dae5eb"))
            painter.drawLine(QPointF(left,y), QPointF(left+width,y))
            painter.setPen(QColor("#375268"))
            painter.drawText(QRectF(0,y-11,left-10,22), Qt.AlignRight | Qt.AlignVCenter,
                             f"{y1-(y1-y0)*i/4:.5g}")
        ticks = sorted(set(xs))
        capacity = max(2, width//90)
        if len(ticks) > capacity:
            ticks = [ticks[round(i*(len(ticks)-1)/(capacity-1))] for i in range(capacity)]
        def screen_x(x):
            return left + width*((x-x0)/(x1-x0) if x1>x0 else .5)
        last = -100
        for x in ticks:
            if screen_x(x)-last >= 85:
                last = screen_x(x)
                painter.drawText(QRectF(last-55,top+height+6,110,24), Qt.AlignCenter, f"{x:g}")
        painter.setPen(Qt.NoPen)
        selected = None
        for x, y, flagged, row in self.points:
            point = QPointF(screen_x(x), top+height*(y1-y)/(y1-y0))
            painter.setBrush(QColor("#bc5815" if flagged else "#00756d"))
            painter.drawEllipse(point, 4, 4)
            if row == self.selected:
                selected = point
        if selected is not None:
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QColor("#17314a"))
            painter.drawEllipse(selected, 7, 7)


class Results(QWidget):
    def __init__(self):
        super().__init__()
        self.signature = None
        layout = QVBoxLayout(self)
        self.title = QLabel("Run a session to see its measurements here.")
        self.title.setWordWrap(True)
        layout.addWidget(self.title)
        bar = QHBoxLayout()
        self.metric, self.axis = QComboBox(), QComboBox()
        for label, field in (("Measurement", self.metric), ("Horizontal axis", self.axis)):
            field.setSizeAdjustPolicy(QComboBox.AdjustToContents)
            bar.addWidget(QLabel(label))
            bar.addWidget(field)
            field.currentIndexChanged.connect(self.plot)
        bar.addStretch()
        layout.addLayout(bar)
        self.chart = Scatter()
        self.chart.setMinimumSize(450, 205)
        layout.addWidget(self.chart, 3)
        self.info = QLabel()
        layout.addWidget(self.info)
        self.table = QTableView()
        self.model = Summary(self)
        self.table.setModel(self.model)
        self.table.setSelectionBehavior(QTableView.SelectRows)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        self.table.horizontalHeader().setDefaultSectionSize(142)
        self.table.selectionModel().currentRowChanged.connect(self.highlight)
        layout.addWidget(self.table, 2)

    def highlight(self, current, previous):
        self.chart.selected = current.row()
        self.chart.update()

    def refresh(self, folder):
        path = folder/"summary.csv"
        rows = []
        try:
            stamp = path.stat().st_size if path.exists() else None
            if self.signature == (path, stamp):
                return
            previous = self.table.currentIndex().row() if self.signature and self.signature[0] == path else -1
            self.title.setText(folder.name)
            if stamp is not None:
                with path.open(encoding="utf-8-sig", newline="") as stream:
                    rows = [row for row in csv.DictReader(stream) if None not in row and None not in row.values()]
            self.signature = (path, stamp)
        except (OSError, UnicodeError, csv.Error) as error:
            self.title.setText(str(error))
            previous = -1
            self.signature = None
        model = self.model
        model.beginResetModel()
        model.rows = rows
        priority = "trial run status b_distance_from_ref_mm b_mm pulse_ms repeat start_d1 end_d1 delta_d1 integrated_d1 unit1 start_d2 end_d2 delta_d2 integrated_d2 unit2 mean_r1 rate_unit1 mean_r2 rate_unit2 flags".split()
        model.keys = sorted(rows[0], key=lambda k:priority.index(k) if k in priority else len(priority)) if rows else []
        model.endResetModel()
        self.chart.selected = -1
        if 0 <= previous < len(rows):
            self.table.selectRow(previous)
        for field in (self.axis, self.metric):
            field.blockSignals(True)
            field.setProperty("lastChoice", field.currentText())
            field.clear()
        self.axis.addItem("Trial / row", "")
        for key, label in (("b_mm","B position (mm)"), ("pulse_ms","Pulse (s)"),
                           ("b_distance_from_ref_mm","B distance from reference (mm)")):
            if any(row.get(key) for row in rows):
                self.axis.addItem(label, key)
        for i in "12":
            for key, unit, label in [("delta_d"+i,"unit"+i,"Dose change"),
                                     ("integrated_d"+i,"unit"+i,"Integrated rate dose"),
                                     ("mean_r"+i,"rate_unit"+i,"Mean rate")]:
                for u in sorted({r.get(unit,"") for r in rows if r.get(key)}):
                    self.metric.addItem(f"{label} · Ch {i} ({u})", (key,unit,u))
        for field in (self.axis, self.metric):
            field.setCurrentText(field.property("lastChoice"))
            field.blockSignals(False)
        self.plot()
        if not rows:
            self.info.setText("No summary rows available yet.")

    def plot(self):
        axis, metric = self.axis.currentData(), self.metric.currentData()
        points = []
        for index, row in enumerate(self.model.rows):
            if not metric or row.get(metric[1], "") != metric[2]:
                continue
            try:
                x = float(row[axis]) if axis else index+1
                y = float(row[metric[0]])
            except (ValueError, KeyError, TypeError):
                continue
            if isfinite(x) and isfinite(y):
                flagged = bool(row.get("flags")) or row.get("status","").lower() != "complete"
                points.append((x/1000 if axis == "pulse_ms" else x, y, flagged, index))
        self.chart.points = points
        self.chart.update()
        self.info.setText(f"{len(points)} of {len(self.model.rows)} rows plotted · Orange indicates flags or incomplete runs")
