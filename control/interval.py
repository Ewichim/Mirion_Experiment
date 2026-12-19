"""Console runner for model playback or the BENCH3 slow inert shuttle."""
import argparse
import json
import os
from pathlib import Path
from time import monotonic, sleep

from profiles import (DEFAULT, bounded, envelope, minimum_period, plan, read,
                      shuttle_period, sweep_models, sweep_schedule)


ROOT = Path(__file__).resolve().parent


def playback(args, refs, offsets):
    profiles = read(DEFAULT)
    profile = profiles[args.study,args.seconds*1000]
    m = plan(profile,refs.get("center",447.69),-1 if refs.get("reverse") else 1,
             refs.get("start",447.69),refs.get("ref",469.15),offsets,args.repeats,
             None if args.sweep or refs.get("auto",True) else refs["park"])
    models = sweep_models(profiles,m) if args.sweep else [m]
    minimum = minimum_period(max(x["profile"]["cycle_end_us"] for x in models)/1e6,m["positions"])
    period = minimum if args.period is None else args.period
    print("Simulation",args.study,"1-10" if args.sweep else args.seconds,"s",envelope([m["start"],m["center"],*(x["park"] for x in models)],
                                                          [m["reference"],*m["positions"]]))
    print(f"Minimum {minimum:.2f} s, scheduled period {period:.2f} s")
    schedule = sweep_schedule(models,period)
    epoch = monotonic()
    for start,b,repeat,model in schedule:
        profile = model["profile"]
        if args.play:
            sleep(max(0,epoch+start-monotonic()))
        print(f"+{start:.2f} s   B {b:.3f} mm   {profile['pulse_ms']//1000} s   repeat {repeat}/{args.repeats}",flush=True)
        if args.play:
            for phase in profile["phases"]:
                sleep(max(0,epoch+start+phase["start_us"]/1e6-monotonic()))
                print("  ",phase["phase"],flush=True)
            sleep(max(0,epoch+start+profile["cycle_end_us"]/1e6-monotonic()))


def inert(args,refs,offsets):
    # Reuse the same acknowledgement, heartbeat, limit and abort handling as the panel.
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from PySide6.QtWidgets import QApplication
    from preview import Preview
    from bench import EXTENDED, SPEEDS, Bench

    origin = bounded("A",args.start)
    end = bounded("A",args.turn)
    stops = [bounded("B",refs["ref"]+d) for d in offsets] if args.distances else []
    minimum = shuttle_period(abs(origin-end),args.speed,stops)
    period = minimum if args.period is None else args.period
    print("Inert shuttle",envelope([origin,end],stops))
    print(f"Minimum {minimum:.2f} s, scheduled period {period:.2f} s")
    if not minimum<=period<=86400 or abs(end-origin)<.1:
        raise ValueError("Check period and A travel (at least 0.1 mm)")
    if len(offsets)*args.repeats>10000 or args.repeats>1000:
        raise ValueError("Maximum 1000 repeats and 10000 total cycles")
    if not args.play:
        return
    qt = QApplication.instance() or QApplication([])
    bench = Bench(ROOT/"sessions",Preview())
    bench.timer.stop()
    bench.port.setText(args.port)
    bench.confirm.setChecked(True)
    bench.targets["A"].setValue(end)
    bench.repeats.setValue(args.repeats)
    bench.stops.setText(",".join(map(str,stops)))
    bench.interval.setValue(period)

    def wait_until(condition):
        last = ""
        while not condition():
            if not bench.link:
                raise ValueError(bench.status.text())
            bench.poll()
            message = bench.progress.text()
            if message and message != last:
                print(message,flush=True)
                last = message
            sleep(.02)

    print("Source removed, area clear, switches checked and independent stop available.")
    print("Will home A"+(" and B" if stops else "")+", position A and start. Ctrl+C aborts.")
    if input("Type INERT to confirm and start: ").strip()!="INERT":
        return
    try:
        bench.toggle()
        wait_until(lambda: bench.verified)
        if bench.version not in SPEEDS or not bench.idle:
            raise ValueError("Expected idle BENCH3 or later")
        if args.speed>17 and bench.version not in EXTENDED:
            raise ValueError("Speeds above 17 mm/s require BENCH4 or later")
        bench.speed.setValue(args.speed)
        for command in (["HA","HB"] if stops else ["HA"])+[f"A {origin:.3f} {args.speed}"]:
            print(command,flush=True)
            bench.done = False
            bench.command_error = ""
            bench.send(command)
            deadline = monotonic()+265
            wait_until(lambda: bench.command_error or (bench.done and bench.idle) or monotonic()>deadline)
            if bench.command_error or not bench.done or not bench.idle:
                raise ValueError(bench.command_error or "Positioning timed out")
        if bench.positions.get("A") is None or abs(bench.positions["A"]-origin)>.045:
            raise ValueError("Start position mismatch")
        bench.start_loop()
        wait_until(lambda: bench.sequence is None)
        if bench.progress.text()!="Inert shuttle complete":
            raise ValueError(bench.progress.text() or bench.status.text())
    finally:
        bench.close_link()
        bench.deleteLater()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study",choices=["ambe","cs137"],default="ambe")
    durations = parser.add_mutually_exclusive_group()
    durations.add_argument("--seconds",type=int,choices=range(1,11),default=1)
    durations.add_argument("--sweep",action="store_true",help="Simulate 1 through 10 s at each B distance")
    parser.add_argument("--distances",help="Comma-separated mm from B minimum")
    parser.add_argument("--repeats",type=int,default=1)
    parser.add_argument("--period",type=float,help="Start-to-start seconds, defaults to minimum")
    parser.add_argument("--play",action="store_true",help="Execute instead of printing the plan")
    parser.add_argument("--inert",action="store_true",help="Slow manual shuttle with explicit endpoints")
    parser.add_argument("--start",type=float)
    parser.add_argument("--turn",type=float)
    parser.add_argument("--speed",type=int,default=10,help="A shuttle speed, 5–200 mm/s")
    parser.add_argument("--port",default="COM7")
    args = parser.parse_args()
    try:
        path = ROOT/"references.json"
        refs = json.loads(path.read_text()) if path.exists() else {}
        distances = [float(x) for x in (args.distances or "0").split(",")]
        if min(distances)<0 or args.repeats<1:
            raise ValueError("Use nonnegative distances and at least one repeat")
        offsets = [-x for x in distances] if refs.get("reverse_b") else distances
        if args.inert:
            if args.sweep or not 5<=args.speed<=200:
                parser.error("Sweep is offline only. Inert speed range is 5–200 mm/s")
            if args.start is None or args.turn is None:
                parser.error("--inert requires --start and --turn")
            if args.distances and "ref" not in refs:
                parser.error("Save the B minimum in the app first")
            inert(args,refs,offsets)
        else:
            playback(args,refs,offsets)
    except (OSError,KeyError,ValueError) as exc:
        parser.error(str(exc))
    except KeyboardInterrupt:
        raise SystemExit("Interrupted")


if __name__=="__main__":
    main()
