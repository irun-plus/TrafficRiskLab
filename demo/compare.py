"""Paired, deterministic response-delay experiment in a synthetic SUMO world."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys
from datetime import datetime

if os.getenv("SUMO_HOME"):
    sys.path.insert(0, str(Path(os.environ["SUMO_HOME"]) / "tools"))

from sumolib import checkBinary
import traci

ROOT = Path(__file__).resolve().parent
STEP = 0.05
LEAD_BRAKE = 2.0


def run(delay, gui):
    """Apply the same deceleration profile, shifting only the follower's onset."""
    command = [checkBinary("sumo-gui" if gui else "sumo"),
               "-n", str(ROOT / "straight.net.xml"), "-r", str(ROOT / "pair.rou.xml"),
               "--step-length", str(STEP), "--seed", "7", "--collision.action", "warn",
               "--collision.mingap-factor", "0", "--no-step-log", "--no-warnings"]
    if gui:
        command += ["--start", "--delay", "45", "--quit-on-end"]
    traci.start(command)
    rows = []
    brakes = {"lead": LEAD_BRAKE, "ego": LEAD_BRAKE + delay}
    try:
        version = traci.getVersion()[1]
        for tick in range(1, round(10 / STEP) + 1):
            traci.simulationStep()
            now = traci.simulation.getTime()
            if tick == 1:
                if set(traci.vehicle.getIDList()) != set(brakes):
                    raise RuntimeError("Both test vehicles must be present on the first step")
                for car in brakes:
                    # Forced trajectories isolate response delay from the normal driver model.
                    traci.vehicle.setSpeedMode(car, 0)
                    traci.vehicle.setSpeed(car, 20.0)
            for car, onset in brakes.items():
                if abs(now - onset) < STEP / 2:
                    traci.vehicle.slowDown(car, 5.0, 3.0)
                if abs(now - onset - 3.0) < STEP / 2:
                    traci.vehicle.setSpeed(car, 5.0)
            gap = (traci.vehicle.getLanePosition("lead") - traci.vehicle.getLength("lead")
                   - traci.vehicle.getLanePosition("ego"))
            hit = any({c.collider, c.victim} == set(brakes) for c in traci.simulation.getCollisions())
            rows.append(dict(time_s=now, gap_m=round(gap, 3),
                             lead_mps=round(traci.vehicle.getSpeed("lead"), 3),
                             ego_mps=round(traci.vehicle.getSpeed("ego"), 3), collision=hit))
            if hit:
                break
    finally:
        traci.close()
    return rows, dict(sumo=version, response_s=delay, min_gap_m=min(r["gap_m"] for r in rows),
                      collision=rows[-1]["collision"], end_s=rows[-1]["time_s"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="Show both runs sequentially")
    args = parser.parse_args()
    folder = ROOT / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    summary = {}
    for case, delay in [("late", 2.5), ("early", 0.5)]:
        rows, summary[case] = run(delay, args.gui)
        with (folder / (case + ".csv")).open("w", newline="", encoding="utf-8") as file:
            table = csv.DictWriter(file, fieldnames=rows[0].keys())
            table.writeheader()
            table.writerows(rows)
    report = json.dumps(summary, indent=2)
    (folder / "summary.json").write_text(report + "\n", encoding="utf-8")
    print(report, folder, sep="\n")


if __name__ == "__main__":
    main()
