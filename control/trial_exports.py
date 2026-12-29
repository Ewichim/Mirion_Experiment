"""Analysis CSVs for completed and flagged dynamic trial windows."""
import csv
from decimal import Decimal


CHANNEL2_FIELDS = ["start_d2", "end_d2", "delta_d2", "integrated_d2", "unit2"]
DOSE_FIELDS = ["start_d1", "end_d1", "delta_d1", "integrated_d1", "unit1", *CHANNEL2_FIELDS]
FIELDS = ["trial", "status", "study", "pulse_ms", "repeat", "planned_repeats", "b_distance_from_ref_mm",
          "b_mm", "b_actual_mm", "window_start_utc", "window_end_utc",
          "baseline_rx", "end_rx", "effective_window_s", "readings", *DOSE_FIELDS, "flags"]
SAMPLE_FIELDS = ["rx_utc", "seconds_from_window_start", "sample_role",
                 "d1", "u1d", "r1", "u1r", "d2", "u2d", "r2", "u2r", "issues"]


def window_samples(rows, start, end):
    """Include exactly the boundary readings and every reading between them."""
    first = next((r for r in reversed(rows) if r[0] <= start), None)
    last = next((r for r in rows if r[0] >= end), None)
    lower = first[0] if first else start
    upper = last[0] if last else end
    samples = [row for row in rows if lower <= row[0] <= upper]
    return first, last, samples


def append_summary(path, record):
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, FIELDS, extrasaction="ignore")
        if new:
            writer.writeheader()
        writer.writerow(record)


class TrialExports:
    def __init__(self, folder, reference):
        self.folder = folder/"analysis"
        self.reference = Decimal(str(reference))
        self.positions = self.folder/"by_position"
        self.trials = self.folder/"trials"
        self.positions.mkdir(parents=True, exist_ok=False)
        self.trials.mkdir()
        self.channel2_reported = False

    def distance(self, b):
        return f"{abs(Decimal(str(b))-self.reference):.3f}"

    def write(self, record, rows, start, end):
        b = Decimal(str(record["b_mm"]))
        record = dict(record, b_distance_from_ref_mm=self.distance(b))
        self.channel2_reported |= any(record.get(key) not in ("", None) for key in CHANNEL2_FIELDS)
        first, last, samples = window_samples(rows, start, end)
        # A flagged trial with a missing boundary still gets its available data.
        # The source detector CSV retains the original unvalidated readings.
        path = self.trials/f"trial_{int(record['trial']):04d}_B_{b:.3f}mm.csv"
        with path.open("x", newline="", encoding="utf-8-sig") as stream:
            writer = csv.writer(stream)
            writer.writerow(SAMPLE_FIELDS)
            for sample in samples:
                stamp, values, issues = sample
                role = ("baseline_and_end" if sample is first and sample is last else
                        "baseline" if sample is first else "end" if sample is last else "inside")
                fields = []
                for key in ("d1", "r1", "d2", "r2"):
                    fields.extend(values.get(key, ("", "")))
                writer.writerow([stamp.isoformat(), round((stamp-start).total_seconds(), 6),
                                 role, *fields, " | ".join(issues)])
        append_summary(self.folder/"all_trials.csv", record)
        append_summary(self.positions/f"B_{b:.3f}mm.csv", record)

    def finish(self, summary_path):
        """Drop channel 2 summary columns if the whole run had no data there."""
        if self.channel2_reported:
            return
        for path in [summary_path, self.folder/"all_trials.csv", *self.positions.glob("*.csv")]:
            if not path.exists():
                continue
            with path.open(encoding="utf-8-sig", newline="") as stream:
                reader = csv.DictReader(stream)
                fields = [key for key in reader.fieldnames if key not in CHANNEL2_FIELDS]
                temp = path.with_suffix(".tmp")
                with temp.open("w", encoding="utf-8-sig", newline="") as out:
                    writer = csv.DictWriter(out, fields, extrasaction="ignore")
                    writer.writeheader()
                    writer.writerows(reader)
            temp.replace(path)
