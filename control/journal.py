"""Operator observations and read-only Mirion snapshots, independent of motion."""
import csv
import json
from time import monotonic
from uuid import uuid4

from profiles import sweep_schedule
from telemetry import inspect_row, utc


class Journal:
    def __init__(self, root, detector, models, period):
        if not models or not detector:
            raise ValueError("Choose a detector and a valid profile plan")
        self.schedule = sweep_schedule(models,period)
        self.detector = detector
        self.index = 0
        self.active = False
        self.closed = False
        self.origin = monotonic()
        self.folder = root / f"{utc():%Y%m%dT%H%M%SZ}_Mirion_{uuid4().hex[:8]}"
        self.folder.mkdir(parents=True)
        config = dict(detector=detector,models=models,period_s=period,
                      clock="Operator marks use host UTC. Detector timestamps are supplied by Mirion.")
        (self.folder/"config.json").write_text(json.dumps(config,indent=2),encoding="utf8")
        with (self.folder/"plan.csv").open("x",newline="",encoding="utf-8-sig") as out:
            writer = csv.writer(out)
            writer.writerow(["trial","planned_start_s","study","nominal_ms","planned_b_mm","repeat"])
            for number,(start,b,repeat,model) in enumerate(self.schedule,1):
                p = model["profile"]
                writer.writerow([number,start,p["study"],p["pulse_ms"],b,repeat])
        self.record("journal_open")

    @property
    def description(self):
        if self.closed:
            return f"Journal closed · {self.index}/{len(self.schedule)} marked complete"
        _,b,repeat,model = self.schedule[self.index]
        p = model["profile"]
        state = "Open" if self.active else "Next"
        return (f"{state} · trial {self.index+1}/{len(self.schedule)} · {p['study']} "
                f"{p['pulse_ms']/1000:g} s · planned B {b:.3f} mm · repeat {repeat}")

    def record(self, event, row=None, logging=None):
        if self.closed:
            raise ValueError("Journal already closed")
        now = utc()
        flags = []
        if event!="journal_open":
            if logging is not True:
                flags.append("Mirion logging idle or unavailable")
            if row:
                if f"{row.get('sn')} / {row.get('iface','')}"!=self.detector:
                    raise ValueError("Detector identity changed")
                flags.extend(inspect_row(row,now)[1])
            else:
                flags.append("Detector unavailable")
        entry = dict(utc=now.isoformat(),elapsed_s=monotonic()-self.origin,
                     trial=self.index+1 if self.active or event=="operator_start" else None,
                     event=event,detector=self.detector,logging_active=logging,flags=flags,
                     snapshot=row)
        with (self.folder/"events.jsonl").open("a",encoding="utf8") as stream:
            stream.write(json.dumps(entry,ensure_ascii=False)+"\n")
        return flags

    def mark(self,row,logging):
        event = "operator_end" if self.active else "operator_start"
        flags = self.record(event,row,logging)
        if self.active:
            self.index += 1
            self.closed = self.index==len(self.schedule)
        self.active = not self.active
        return flags

    def end(self,row,logging):
        self.record("operator_interrupted" if self.active else "journal_closed",row,logging)
        self.active = False
        self.closed = True
