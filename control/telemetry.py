"""Source rows stay intact. Calculations use each channel's native units."""
import csv
from datetime import datetime, timezone
from decimal import Decimal, InvalidOperation
from pathlib import Path
import requests


def utc():
    return datetime.now(timezone.utc)


def timestamp(row):
    for key in ("ts_rx_iso", "rx_iso", "time"):
        if row.get(key):
            stamp = datetime.fromisoformat(str(row[key]))
            if stamp.tzinfo is None:
                break
            return stamp
    raise ValueError("Missing timezone-aware timestamp")


def historical(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if row.get("record_kind", "telemetry") == "telemetry":
                yield row


def synthetic(sn, elapsed):
    unit = "mrem" if sn == "SIM-01" else "µSv"
    return dict(sn=sn, ts_rx_iso=utc().isoformat(), record_kind="telemetry",
                d1=round(1 + elapsed / 1000, 8), r1=3.6, u1d=unit, u1r=unit+"/h",
                d2=round(.2 + elapsed / 10000, 8), r2=.36,
                u2d=unit+"(N)", u2r=unit+"/h(N)")


def inspect_row(row, now, max_age=5):
    issues, values = [], {}
    try:
        age = (now - timestamp(row)).total_seconds()
        if age > max_age or age < -1:
            issues.append("stale" if age > max_age else "future timestamp")
    except (ValueError, TypeError, OverflowError):
        issues.append("invalid timestamp")
    if not row.get("sn"):
        issues.append("missing serial")
    time_ok = not issues
    for i in "12":
        for kind in "dr":
            key = kind+i
            raw = row.get(key)
            unit = str(row.get("u"+i+kind) or "").strip()
            if raw is None or not str(raw).strip():
                issues.append(key+" missing")
                continue
            try:
                number = Decimal(str(raw))
                if not number.is_finite() or number < 0 or number.adjusted() > 100:
                    raise ValueError
            except (InvalidOperation, ValueError):
                issues.append(key+" invalid")
                continue
            if not unit or unit.lower() in ("unknown", "none", "?", "n/a"):
                issues.append(key+" missing unit")
                continue
            if str(row.get("qa_"+key+"_held")).lower() in ("true", "1"):
                issues.append(key+" held")
                continue
            if time_ok:
                values[key] = (number, unit)
    return values, issues


class Mirion:
    """Local backend. Reads telemetry; the only change it may request is starting
    or stopping the logger's own session files. Never follow redirects or use
    proxy settings. One instance per thread."""
    URL = "http://127.0.0.1:8765/"

    def __init__(self):
        self.http = requests.Session()
        self.http.trust_env = False

    @staticmethod
    def checked(response):
        if response.status_code != 200:
            raise ConnectionError(f"HTTP {response.status_code}")
        data = response.json()
        if not isinstance(data, dict) or data.get("ok") is not True:
            raise ConnectionError("Invalid response")
        return data

    def get(self, endpoint):
        if endpoint not in ("health", "snapshot"):
            raise ValueError(endpoint)
        return self.checked(self.http.get(self.URL+endpoint, timeout=(1, 2), allow_redirects=False))

    def logging(self, action):
        """Returns True when this call changed the logging state."""
        if action not in ("start", "stop"):
            raise ValueError(action)
        # Starting restarts the detector workers, so allow a longer reply.
        data = self.checked(self.http.post(self.URL+"logging/"+action, json={},
                                           timeout=(1, 10), allow_redirects=False))
        return bool(data.get("changed"))
