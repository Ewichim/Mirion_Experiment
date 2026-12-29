"""Offline, millimetre-based OpenMC review. No device dependencies."""
import csv
from math import ceil, isfinite
from pathlib import Path

DEFAULT = Path(__file__).resolve().parents[1] / "files" / "cs137_ambe_1_10s"
LIMIT = {"A": 890.387, "B": 933.306}
B_RUN_SPEED = 10  # mm/s
A_POSITION_SPEED = 50  # mm/s, A moves between parks outside the scoring windows
# BENCH5 P-command ceilings. Keep in step with firmware/InertBench.
PROFILE_MAX_SPEED, PROFILE_MAX_ACCEL = 1000, 2000
COMMAND_OVERHEAD = 1.0  # s allowed for each positioning command and its acknowledgement
WINDOW_GUARD = 1.0  # seconds between trial measurement and the next motion
LABEL = {"ambe": "AmBe · REM ball", "ambe_two_rows": "AmBe · two rows", "cs137": "Cs-137"}


def bounded(axis, value):
    if not 5 <= value <= LIMIT[axis]:
        raise ValueError(f"{axis} coordinate {value:g} outside 5–{LIMIT[axis]} mm")
    return value


def read(folder):
    def rows(name):
        with (Path(folder) / name).open(encoding="utf-8-sig", newline="") as f:
            for row in csv.DictReader(f):
                key = row["study"], int(row["pulse_ms"])
                values = {k: float(v) for k, v in row.items()
                          if k not in ("study", "phase", "pulse_ms")}
                if not all(map(isfinite, values.values())):
                    raise ValueError("Non-finite profile value")
                yield key, row.get("phase"), values

    profiles = {}
    for key, _, data in rows("motion_patterns.csv"):
        if key in profiles:
            raise ValueError("Duplicate profile")
        profiles[key] = dict(data, phases=[], study=key[0], pulse_ms=key[1])
    current = {(k, s*1000) for k in ("ambe","cs137") for s in range(1,11)}
    legacy = {(k, s) for k in LABEL for s in (1000, 5000, 10000)}
    if set(profiles) not in (current, legacy):
        raise ValueError("Expected the complete 20-profile or legacy 9-profile set")
    for key, name, data in rows("motion_phases.csv"):
        profiles[key]["phases"].append(dict(data, phase=name))
    for p in profiles.values():
        phases = p["phases"]
        if [q["phase"] for q in phases] != ["out_accel", "out_brake", "dwell", "return_accel", "return_brake"]:
            raise ValueError("Unexpected phase order")
        t, y, v = 0, p["park_y_mm"], 0
        for q in phases:
            dt = (q["end_us"] - t) / 1e6
            a = q["acceleration_mm_s2"]
            if (q["start_us"] != t or dt <= 0 or q["start_y_mm"] != y or
                    q["start_velocity_mm_s"] != v or abs(v) > 1000 or abs(a) > 2000 or
                    abs(v + a*dt - q["end_velocity_mm_s"]) > .01 or
                    abs(y + v*dt + a*dt**2/2 - q["end_y_mm"]) > .01):
                raise ValueError("Inconsistent phase data")
            t, y, v = q["end_us"], q["end_y_mm"], q["end_velocity_mm_s"]
        d = phases[2]
        if (t != p["cycle_end_us"] or y != p["park_y_mm"] or v or
                d["start_y_mm"] != p["dwell_y_mm"] or d["start_velocity_mm_s"] or
                d["acceleration_mm_s2"] or d["end_us"]-d["start_us"] != p["hold_ms"]*1000 or
                not 0 <= p["gate_start_us"] < p["gate_end_us"] <= t or
                p["gate_end_us"]-p["gate_start_us"] != p["pulse_ms"]*1000):
            raise ValueError("Inconsistent cycle or gate")
    return profiles


def minimum_period(cycle, stops, b_speed=B_RUN_SPEED):
    transfer = max((abs(b-a) for a,b in zip(stops,stops[1:])), default=0)/b_speed
    return ceil((cycle+transfer)*100-1e-8)/100


def shuttle_period(distance,speed,stops,b_speed=B_RUN_SPEED):
    seconds = distance/speed
    if speed>17:
        # BENCH4 uses a 500 mm/s² ramp on each leg above the single-step range.
        seconds = (seconds+speed/500 if distance>=speed**2/500
                   else 2*(distance/500)**.5)
    return minimum_period(2*seconds+1,stops,b_speed)


SWEEP_DEFAULT = "1, 2, 3, 4, 7, 10"
SWEEP_ALL = "1, 2, 3, 4, 5, 6, 7, 8, 9, 10"


def pulse_plan(text, repeats=None):
    """Sweep pulses as [(seconds, repeats)], shortest first.

    Comma separated whole seconds 1–10. "7x4" runs the 7 s pulse 4 times at each
    B distance; a bare "7" uses `repeats` (Trials per position), or None if not given."""
    values = {}
    for part in str(text).replace(" ", "").lower().split(","):
        if not part:
            continue
        seconds, _, count = part.partition("x")
        if not seconds.isdigit() or not 1 <= int(seconds) <= 10:
            raise ValueError("Sweep pulse lengths must be whole seconds from 1 to 10")
        if _ and (not count.isdigit() or not 1 <= int(count) <= 1000):
            raise ValueError(f"Repeats in '{part}' must be a whole number from 1 to 1000")
        n = int(count) if _ else repeats
        if values.get(int(seconds), n) != n:
            raise ValueError(f"{seconds} s is listed twice with different repeats")
        values[int(seconds)] = n
    if not values:
        raise ValueError("Enter at least one sweep pulse length")
    return sorted(values.items())


def pulse_list(text):
    """Pulse lengths for a sweep, shortest first (repeats ignored)."""
    return [seconds for seconds, _ in pulse_plan(text)]


def sweep_models(profiles,model,pulses=range(1,11)):
    """One model per pulse. `pulses` holds seconds, or (seconds, repeats) pairs from
    pulse_plan; a bare length or None repeats uses the model's own repeats."""
    study = model["profile"]["study"]
    pulses = [p if isinstance(p, tuple) else (p, None) for p in pulses]
    pulses = [(s, n or model["repeats"]) for s, n in pulses]
    if len(model["positions"])*sum(n for _, n in pulses)>10000:
        raise ValueError("The sweep exceeds 10,000 trials")
    models = []
    for seconds, repeats in pulses:
        profile = profiles.get((study,seconds*1000))
        if profile is None:
            raise ValueError("Import the 1–10 second dataset for this sweep")
        park = model["center"]+model["sign"]*(profile["park_y_mm"]-profile["dwell_y_mm"])
        models.append(dict(model,profile=profile,park=bounded("A",park),repeats=repeats))
    return models


def sweep_trials(models):
    return sum(len(m["positions"])*m["repeats"] for m in models)


def sweep_schedule(models, period, minimum=None):
    first = models[0]
    if minimum is None:
        minimum = minimum_period(max(m["profile"]["cycle_end_us"] for m in models)/1e6,
                                 first["positions"])
    if not minimum<=period<=86400:
        raise ValueError(f"Sweep requires a period of at least {minimum:.2f} s")
    schedule = []
    for target in first["positions"]:
        for model in models:
            for trial in range(1,model["repeats"]+1):
                schedule.append((len(schedule)*period,target,trial,model))
    return schedule


def scoring(profile):
    """Parked seconds before the move and after its return. Together with the
    cycle they form the scoring window (12 s for the supplied profiles)."""
    return profile.get("park_before_us", 0)/1e6, profile.get("park_after_us", 0)/1e6


def live_minimum_period(models):
    """Minimum nominal cycle interval. Repositioning extends the interval."""
    cycle = max(m["profile"]["cycle_end_us"] for m in models)/1e6
    return ceil((cycle + WINDOW_GUARD)*100 - 1e-8)/100


def check_profile_limits(profile):
    if profile["peak_speed_mm_s"] > PROFILE_MAX_SPEED or profile["acceleration_mm_s2"] > PROFILE_MAX_ACCEL:
        raise ValueError(f"{profile['study']} {profile['pulse_ms']} ms exceeds "
                         f"{PROFILE_MAX_SPEED} mm/s or {PROFILE_MAX_ACCEL} mm/s²")


def envelope(a, b):
    def span(values):
        return f"{min(values):.3f} to {max(values):.3f} mm"
    return f"A {span(a)}   |   B {span(b) if b else 'stationary'}"


def timeline(model, period):
    """Model clock starts after initial positioning. B moves after the last repeat."""
    cycle = model["profile"]["cycle_end_us"]/1e6
    stops = model["positions"]
    minimum = minimum_period(cycle,stops)
    if not minimum <= period <= 86400:
        raise ValueError(f"Choose a start interval of {minimum:.2f} to 86400 s")
    for group,b in enumerate(stops):
        for repeat in range(model["repeats"]):
            index = group*model["repeats"]+repeat
            yield index*period,b,repeat+1


def plan(profile, center, sign, start, reference, offsets, repeats, park=None):
    if sign not in (-1, 1) or not offsets or not 1 <= repeats*len(offsets) <= 10000:
        raise ValueError("Choose 1–10,000 total trials and a direction")
    mapped = center + sign*(profile["park_y_mm"] - profile["dwell_y_mm"])
    if park is not None and abs(park-mapped) > .022:
        raise ValueError(f"Park must match {mapped:.3f} mm to preserve this stroke")
    return dict(profile=profile, center=bounded("A", center), sign=sign,
                start=bounded("A", start), park=bounded("A", mapped),
                reference=bounded("B", reference), repeats=repeats,
                positions=[bounded("B", reference+x) for x in offsets])


def position(p, seconds):
    profile = p["profile"]
    for q in profile["phases"]:
        if seconds*1e6 <= q["end_us"]:
            dt = max(0, seconds - q["start_us"]/1e6)
            y = q["start_y_mm"] + dt*q["start_velocity_mm_s"] + .5*dt**2*q["acceleration_mm_s2"]
            return p["center"] + p["sign"]*(y-profile["dwell_y_mm"])
    return p["park"]
