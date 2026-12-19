"""Estimated seconds from Start, with milestones for updating the countdown."""
from dataclasses import dataclass
from math import ceil
from itertools import islice
from statistics import median
from experiment import REPLAY_STEP
from telemetry import historical, timestamp

from live import rehome_plan
from rails import HOME_APPROACH_MM, nearest, home_position, TRAVEL_STEPS, STEP_MM
from profiles import (A_POSITION_SPEED, B_RUN_SPEED, COMMAND_OVERHEAD, LIMIT,
                      WINDOW_GUARD, live_minimum_period, sweep_schedule)

# BENCH6 seeks A at 35 mm/s and B at 10 mm/s. Initial positions are unknown.
LATCH = 2.5  # release, relatch and backoff allowance per axis
READING = 4  # estimated wait for a new Mirion sample
# Unknown first seek, two latches, trapezoidal crossing and final slow seek.
STARTUP = READING + 2 + sum(
    (length/2 + 60)/speed + 2*LATCH + (length-65)/200 + 200/500
    for length, speed in ((LIMIT["A"]+5, 35), (LIMIT["B"]+5, 10)))


def initial(axis, target):
    return home_position(axis, nearest(axis, target))



def duration(seconds):
    hours, rest = divmod(ceil(max(0, seconds)), 3600)
    minutes, seconds = divmod(rest, 60)
    return f"{hours:02}:{minutes:02}:{seconds:02}"


@dataclass
class Estimate:
    total: float
    starts: list
    homes: tuple = ()


def replay_seconds(path, seconds):
    rows = historical(path)
    try:
        stamps = [timestamp(row) for row in islice(rows, 64)]
    finally:
        rows.close()
    gaps = [(b-a).total_seconds() for a,b in zip(stamps, stamps[1:]) if b>a]
    if not gaps:
        raise ValueError("No replay intervals")
    return REPLAY_STEP*(1+ceil(seconds/median(gaps)))


def move(a, b, speed):
    return abs(b-a)/speed + COMMAND_OVERHEAD if abs(b-a) > .0225 else 0


def stationary(seconds, model=None):
    if model is None:
        return Estimate(READING+seconds, [READING])
    park = model["park"]
    leg = move(park, model["center"], A_POSITION_SPEED)
    clock = STARTUP + move(initial("A", park), park, A_POSITION_SPEED)
    previous = initial("B", model["positions"][0])
    starts = []
    for b in model["positions"]:
        clock += move(previous, b, B_RUN_SPEED) + leg
        starts.append(clock)
        clock += seconds + leg
        previous = b
    return Estimate(clock, starts)


def dynamic(models, period, rehome):
    schedule = sweep_schedule(models, period, minimum=live_minimum_period(models))
    homes = rehome_plan(schedule) if rehome else {}
    _, b, _, model = schedule[0]
    clock = STARTUP + move(initial("B", b), b, B_RUN_SPEED) + move(initial("A", model["park"]), model["park"], A_POSITION_SPEED)
    clock += READING + COMMAND_OVERHEAD
    starts = [clock]
    for index, (_, b, _, model) in enumerate(schedule):
        if index:
            clock += period + READING
            _, old_b, _, old = schedule[index-1]
            travel = move(old_b, b, B_RUN_SPEED)
            if index in homes:
                side = nearest("A", old["park"])
                distance = min(old["park"], TRAVEL_STEPS["A"]*STEP_MM-old["park"])
                approach = min(distance, HOME_APPROACH_MM)
                pause = travel + move(distance, approach, A_POSITION_SPEED) + approach/35 + LATCH
                pause += move(home_position("A", side), model["park"], A_POSITION_SPEED) + READING
                clock += pause + COMMAND_OVERHEAD
            else:
                travel += move(old["park"], model["park"], A_POSITION_SPEED)
                if travel:
                    clock += travel + READING + COMMAND_OVERHEAD
            starts.append(clock)
    return Estimate(clock+period-WINDOW_GUARD+READING, starts, tuple(homes))
