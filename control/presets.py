"""Versioned editor settings, independent of session logs and hardware confirmations."""
import json
from pathlib import Path
from math import isfinite

from PySide6.QtCore import QSaveFile, QIODevice, QSignalBlocker
from PySide6.QtWidgets import QCheckBox, QLineEdit

from profiles import SWEEP_ALL, pulse_list, read
from telemetry import historical


def controls(window):
    p = window.preview
    return dict(**p.fields, reverse=p.reverse, reverse_b=p.reverse_b, auto=p.auto,
                distances=p.offsets, repeats=p.repeat, sweep=p.sweep, pulses=p.pulses, period=p.period,
                name=window.name, port=window.port, rehearsal=window.rehearsal,
                rehome=window.rehome_a, logging=window.mirion_log, profile=window.use_profile,
                exposure=window.duration, count=window.count, fault=window.fault,
                static_minutes=window.minutes[4], background_minutes=window.minutes[5])


def value(field):
    if isinstance(field, QCheckBox):
        return field.isChecked()
    if isinstance(field, QLineEdit):
        return field.text()
    return field.value()


def save(window, path):
    p = window.preview
    data = dict(version=1, mode=window.mode.currentText(), detector=window.detector.currentText(),
                replay=window.path if window.mode.currentIndex() == 1 else "",
                folder=str(p.folder) if p.choice.currentData() else "",
                selected=p.choice.currentData(),
                settings={key:value(field) for key, field in controls(window).items()})
    payload = json.dumps(data, ensure_ascii=False, indent=2).encode("utf8")
    out = QSaveFile(str(path))
    if not out.open(QIODevice.WriteOnly) or out.write(payload) != len(payload) or not out.commit():
        raise OSError(out.errorString())


def load(window, path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    fields = controls(window)
    settings = data["settings"]
    # Configurations saved before pulse selection always swept 1–10 s.
    settings.setdefault("pulses", SWEEP_ALL)
    # External detector is a per-run choice: older presets may hold "external"; it is ignored.
    pulse_list(settings["pulses"])
    mode = window.mode.findText(data["mode"])
    if data["version"] != 1 or mode < 0 or not isinstance(data["detector"], str):
        raise ValueError("Unsupported experiment configuration")
    # Validate the full preset and referenced files before changing the editor.
    for key, field in fields.items():
        item = settings[key]
        if type(item) is not type(value(field)):
            raise ValueError(f"Invalid {key}")
        if not isinstance(field, (QCheckBox, QLineEdit)):
            if not isfinite(item) or not field.minimum() <= item <= field.maximum():
                raise ValueError(f"Out of range: {key}")
    p = window.preview
    profiles = read(data["folder"]) if data["folder"] else {}
    selected = tuple(data["selected"]) if data["selected"] else None
    if selected not in profiles and (profiles or mode in (3, 4) or settings["profile"] and mode < 2):
        raise ValueError("Selected profile unavailable")
    if mode == 1:
        rows = historical(data["replay"])
        try:
            first = next(rows, {})
        finally:
            rows.close()
        if not first.get("sn") or first["sn"] != data["detector"] or "d1" not in first:
            raise ValueError("Replay detector mismatch")
        window.path, window.serial = data["replay"], first["sn"]
    p.stop_playback()
    blockers = [QSignalBlocker(field) for field in [*fields.values(), p.choice, window.mode]]
    try:
        if profiles:
            p.set_profiles(data["folder"], profiles)
            p.choice.setCurrentIndex(sorted(profiles).index(selected))
        for key, field in fields.items():
            item = settings[key]
            if isinstance(field, QCheckBox):
                field.setChecked(item)
            elif isinstance(field, QLineEdit):
                field.setText(item)
            else:
                field.setValue(item)
        window.mode.setCurrentIndex(mode)
    finally:
        for blocker in blockers:
            blocker.unblock()
    p.refresh()
    window.source()
    detector = data["detector"]
    if detector:
        if mode >= 2:
            window.detector.addItem(detector)
        window.detector.setCurrentText(detector)
    window.selection()
