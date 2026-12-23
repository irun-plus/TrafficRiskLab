#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Standalone SUMO controller for the scene11 manual yielding demo."""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
from pathlib import Path


def prepare_sumo_path() -> None:
    try:
        import traci  # noqa: F401
        return
    except ImportError:
        pass
    sumo_home = os.environ.get("SUMO_HOME")
    if sumo_home:
        tools = str(Path(sumo_home) / "tools")
        if tools not in sys.path:
            sys.path.append(tools)


prepare_sumo_path()

try:
    import traci
    from traci.exceptions import TraCIException
except ImportError as exc:
    raise SystemExit("Cannot import traci. Install SUMO or set SUMO_HOME.") from exc


ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "collect_accident_data_rou" / "simulation.sumocfg"

PARKED = {"parked_1", "parked_2", "parked_3"}
WEST_EAST_MAIN = "west_east_main"
EAST_WEST_MAIN = "east_west_main"

# Lateral position is relative to the vehicle direction.
UPPER_WE_LAT = 1.55
LOWER_WE_LAT = -1.55
LOWER_EW_LAT = 1.55
UPPER_EW_LAT = -1.55

BOTTLENECK_CENTER_X = 53.0
BOTTLENECK_MIN_X = 47.0
BOTTLENECK_MAX_X = 59.0
WAIT_BEHIND_MARGIN = 8.0
PASS_CLEARANCE = 8.0
YIELD_APPROACH_SPEED = 2.5
RETURN_SPEED = 1.8
LATERAL_STEP = 0.25

WAITING_FOR_LOCAL_RISK = "WAITING_FOR_LOCAL_RISK"
YIELDING_TO_LOWER = "YIELDING_TO_LOWER"
WAITING_BEHIND_PARKED = "WAITING_BEHIND_PARKED"
RETURNING_TO_UPPER = "RETURNING_TO_UPPER"
RECOVERED = "RECOVERED"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the scene11 manual-yield SUMO demo.")
    parser.add_argument("--nogui", action="store_true", help="Use the command-line SUMO binary.")
    parser.add_argument("--max-time", type=float, default=70.0)
    parser.add_argument("--hold-after-recovery", type=float, default=42.0)
    parser.add_argument("--auto-risk-gap", type=float, default=35.0)
    return parser.parse_args()


def find_binary(gui: bool) -> str:
    name = "sumo-gui" if gui else "sumo"
    found = shutil.which(name)
    if found:
        return found
    sumo_home = os.environ.get("SUMO_HOME")
    if sumo_home:
        suffix = ".exe" if os.name == "nt" else ""
        candidate = Path(sumo_home) / "bin" / f"{name}{suffix}"
        if candidate.exists():
            return str(candidate)
    raise FileNotFoundError(f"Cannot find {name}. Set SUMO_HOME or PATH.")


def exists(veh_id: str) -> bool:
    return veh_id in traci.vehicle.getIDList()


def physical_x(veh_id: str) -> float:
    if not exists(veh_id):
        return math.nan
    return traci.vehicle.getPosition(veh_id)[0]


def lat_pos(veh_id: str) -> float:
    if not exists(veh_id):
        return math.nan
    return traci.vehicle.getLateralLanePosition(veh_id)


def set_speed(veh_id: str, speed: float) -> None:
    if exists(veh_id):
        traci.vehicle.setSpeed(veh_id, speed)


def move_lateral_toward(veh_id: str, target: float, max_step: float = LATERAL_STEP) -> bool:
    """Move laterally toward a target position with a bounded per-step offset."""
    if not exists(veh_id):
        return False
    current = lat_pos(veh_id)
    error = target - current
    if abs(error) <= 0.08:
        return True
    limited_error = max(-max_step, min(max_step, error))
    traci.vehicle.changeSublane(veh_id, limited_error)
    return False


def configure_vehicle(veh_id: str) -> None:
    """Disable autonomous lane changing so this script owns lateral motion."""
    try:
        traci.vehicle.setLaneChangeMode(veh_id, 0)
        traci.vehicle.setSpeedMode(veh_id, 31)
        traci.vehicle.setSpeed(veh_id, -1.0)
    except TraCIException:
        pass


def choose_priority_vehicle(we_x: float, ew_x: float) -> str | None:
    if we_x != we_x or ew_x != ew_x:
        return None
    we_distance = abs(BOTTLENECK_CENTER_X - we_x)
    ew_distance = abs(ew_x - BOTTLENECK_CENTER_X)
    return WEST_EAST_MAIN if we_distance <= ew_distance else EAST_WEST_MAIN


def other_main_vehicle(veh_id: str) -> str:
    return EAST_WEST_MAIN if veh_id == WEST_EAST_MAIN else WEST_EAST_MAIN


def upper_lateral(veh_id: str) -> float:
    return UPPER_WE_LAT if veh_id == WEST_EAST_MAIN else UPPER_EW_LAT


def lower_lateral(veh_id: str) -> float:
    return LOWER_WE_LAT if veh_id == WEST_EAST_MAIN else LOWER_EW_LAT


def reached_wait_position(veh_id: str, x_pos: float) -> bool:
    if veh_id == WEST_EAST_MAIN:
        return x_pos >= BOTTLENECK_MIN_X - WAIT_BEHIND_MARGIN
    return x_pos <= BOTTLENECK_MAX_X + WAIT_BEHIND_MARGIN


def priority_has_cleared(veh_id: str, x_pos: float) -> bool:
    if veh_id == WEST_EAST_MAIN:
        return x_pos >= BOTTLENECK_MAX_X + PASS_CLEARANCE
    return x_pos <= BOTTLENECK_MIN_X - PASS_CLEARANCE


def main() -> int:
    args = parse_args()
    os.chdir(CONFIG.parent)
    binary = find_binary(not args.nogui)
    command = [
        binary,
        "-c", CONFIG.name,
        # Only the external warning scenario schedules long stops for both main cars.
        "--route-files", "carlavtypes.rou.xml,yield.rou.xml",
        "--start",
        "--quit-on-end", "true",
        "--no-step-log", "true",
        "--duration-log.disable", "true",
    ]

    state = WAITING_FOR_LOCAL_RISK
    recovered_at: float | None = None
    configured: set[str] = set()
    priority_vehicle: str | None = None
    yielding_vehicle: str | None = None
    collision_count = 0
    last_sample: tuple[float, str, float, float, float, str] | None = None

    print(f"[INFO] start: {' '.join(command)}")
    traci.start(command, label="scene11_manual_yield")
    traci.switch("scene11_manual_yield")

    try:
        while traci.simulation.getTime() <= args.max_time:
            traci.simulationStep()
            now = traci.simulation.getTime()
            ids = set(traci.vehicle.getIDList())

            for veh_id in ids - configured:
                configure_vehicle(veh_id)
                configured.add(veh_id)

            for veh_id in PARKED:
                if exists(veh_id):
                    set_speed(veh_id, 0.0)
                    move_lateral_toward(veh_id, LOWER_WE_LAT)

            if exists(WEST_EAST_MAIN) and exists(EAST_WEST_MAIN):
                we_x = physical_x(WEST_EAST_MAIN)
                ew_x = physical_x(EAST_WEST_MAIN)

                if state == WAITING_FOR_LOCAL_RISK:
                    move_lateral_toward(WEST_EAST_MAIN, UPPER_WE_LAT)
                    move_lateral_toward(EAST_WEST_MAIN, UPPER_EW_LAT)
                    if abs(we_x - ew_x) <= args.auto_risk_gap:
                        traci.vehicle.setColor(WEST_EAST_MAIN, (255, 0, 0, 255))
                        traci.vehicle.setColor(EAST_WEST_MAIN, (255, 0, 0, 255))
                        priority_vehicle = choose_priority_vehicle(we_x, ew_x)
                        if priority_vehicle is not None:
                            yielding_vehicle = other_main_vehicle(priority_vehicle)
                            state = YIELDING_TO_LOWER
                            print(f"[{now:5.1f}s] local risk trigger: priority={priority_vehicle}, yielding={yielding_vehicle}")

                if state != WAITING_FOR_LOCAL_RISK and priority_vehicle is not None and yielding_vehicle is not None:
                    if exists(priority_vehicle):
                        move_lateral_toward(priority_vehicle, upper_lateral(priority_vehicle))
                        set_speed(priority_vehicle, -1.0)

                    yielding_x = physical_x(yielding_vehicle)
                    if state == YIELDING_TO_LOWER:
                        move_lateral_toward(yielding_vehicle, lower_lateral(yielding_vehicle))
                        if reached_wait_position(yielding_vehicle, yielding_x):
                            set_speed(yielding_vehicle, 0.0)
                            state = WAITING_BEHIND_PARKED
                            print(f"[{now:5.1f}s] {yielding_vehicle} waits behind parked vehicles")
                        else:
                            set_speed(yielding_vehicle, YIELD_APPROACH_SPEED)

                    elif state == WAITING_BEHIND_PARKED:
                        move_lateral_toward(yielding_vehicle, lower_lateral(yielding_vehicle))
                        set_speed(yielding_vehicle, 0.0)
                        if exists(priority_vehicle) and priority_has_cleared(priority_vehicle, physical_x(priority_vehicle)):
                            state = RETURNING_TO_UPPER
                            print(f"[{now:5.1f}s] {priority_vehicle} cleared bottleneck; {yielding_vehicle} returns")

                    elif state == RETURNING_TO_UPPER:
                        reached_upper = move_lateral_toward(yielding_vehicle, upper_lateral(yielding_vehicle))
                        if reached_upper:
                            set_speed(yielding_vehicle, -1.0)
                            recovered_at = now
                            state = RECOVERED
                            print(f"[{now:5.1f}s] {yielding_vehicle} returned to upper lane")
                        else:
                            set_speed(yielding_vehicle, RETURN_SPEED)

                    elif state == RECOVERED:
                        move_lateral_toward(yielding_vehicle, upper_lateral(yielding_vehicle))
                        set_speed(yielding_vehicle, -1.0)

            if (
                state != WAITING_FOR_LOCAL_RISK
                and priority_vehicle is not None
                and yielding_vehicle is not None
                and not (exists(WEST_EAST_MAIN) and exists(EAST_WEST_MAIN))
            ):
                if exists(yielding_vehicle):
                    if state == WAITING_BEHIND_PARKED:
                        move_lateral_toward(yielding_vehicle, lower_lateral(yielding_vehicle))
                        set_speed(yielding_vehicle, 0.0)
                        if not exists(priority_vehicle):
                            state = RETURNING_TO_UPPER
                            print(f"[{now:5.1f}s] {priority_vehicle} left network; {yielding_vehicle} returns")

                    elif state == RETURNING_TO_UPPER:
                        reached_upper = move_lateral_toward(yielding_vehicle, upper_lateral(yielding_vehicle))
                        if reached_upper:
                            set_speed(yielding_vehicle, -1.0)
                            recovered_at = now
                            state = RECOVERED
                            print(f"[{now:5.1f}s] {yielding_vehicle} returned to upper lane")
                        else:
                            set_speed(yielding_vehicle, RETURN_SPEED)

                    elif state == RECOVERED:
                        move_lateral_toward(yielding_vehicle, upper_lateral(yielding_vehicle))
                        set_speed(yielding_vehicle, -1.0)

                elif state == RETURNING_TO_UPPER:
                    recovered_at = now
                    state = RECOVERED
                    print(f"[{now:5.1f}s] {yielding_vehicle} left network after returning")

            for veh_id in (WEST_EAST_MAIN, EAST_WEST_MAIN):
                if exists(veh_id):
                    x, y = traci.vehicle.getPosition(veh_id)
                    lat = traci.vehicle.getLateralLanePosition(veh_id)
                    last_sample = (now, veh_id, x, y, lat, state)

            collision_count += len(traci.simulation.getCollisions())

            if recovered_at is not None and now - recovered_at >= args.hold_after_recovery:
                break

            if traci.simulation.getMinExpectedNumber() == 0:
                break

    except TraCIException as exc:
        print(f"[ERROR] TraCI error: {exc}")
        return 1
    finally:
        try:
            traci.close(False)
        except Exception:
            pass

    print(f"[INFO] final state: {state}")
    print(f"[INFO] priority/yielding: {priority_vehicle}/{yielding_vehicle}")
    print(f"[INFO] last sample: {last_sample}")
    print(f"[INFO] collisions: {collision_count}")
    return 0 if state == RECOVERED and collision_count == 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
