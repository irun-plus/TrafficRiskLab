#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import logging
import os
import sys
import time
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
    import traci  # pylint: disable=import-error
except ImportError as exc:
    raise SystemExit("Cannot import traci. Install SUMO or set SUMO_HOME.") from exc


SCENE_DIR = Path(__file__).resolve().parent
DEFAULT_TRACE = SCENE_DIR / "control_yield_omnet_trace.csv"

PARKED = {"parked_1", "parked_2", "parked_3"}
WEST_EAST_MAIN = "west_east_main"
EAST_WEST_MAIN = "east_west_main"

UPPER_WE_LAT = 1.55
LOWER_WE_LAT = -1.55
LOWER_EW_LAT = 1.55
UPPER_EW_LAT = -1.55

NATIVE_SPEED_MODE = 31
NATIVE_LANE_CHANGE_MODE = 0
RED = (255, 0, 0)
BOTTLENECK_CENTER_X = 53.0
BOTTLENECK_MIN_X = 47.0
BOTTLENECK_MAX_X = 59.0
WAIT_BEHIND_MARGIN = 8.0
PASS_CLEARANCE = 8.0
YIELD_APPROACH_SPEED = 2.5
RETURN_SPEED = 1.8
LATERAL_STEP = 0.25

WAITING_FOR_OMNET_RISK = "WAITING_FOR_OMNET_RISK"
YIELDING_TO_LOWER = "YIELDING_TO_LOWER"
WAITING_BEHIND_PARKED = "WAITING_BEHIND_PARKED"
RETURNING_TO_UPPER = "RETURNING_TO_UPPER"
RECOVERED = "RECOVERED"


class State:
    APPROACH = "APPROACH"
    EW_YIELDING = "EW_YIELDING"
    EW_WAITING = "EW_WAITING"
    WE_PASSING = "WE_PASSING"
    EW_RETURNING = "EW_RETURNING"
    RECOVERED = "RECOVERED"


class ExternalSumoClient:
    """TraCI client used after OMNeT++/Veins in a multi-client SUMO run."""

    def __init__(self, host: str, port: int, client_order: int, num_retries: int, retry_interval: float):
        self.host = host
        self.port = port
        self.client_order = client_order
        self.num_retries = num_retries
        self.retry_interval = retry_interval
        self.connected = False
        self.spawned_actors: set[str] = set()
        self.destroyed_actors: set[str] = set()
        self._connect()

    def _connect(self) -> bool:
        logging.info(
            "Connecting to external SUMO TraCI server at %s:%s as client order %s",
            self.host,
            self.port,
            self.client_order,
        )
        for attempt in range(1, self.num_retries + 1):
            try:
                traci.init(host=self.host, port=self.port, numRetries=10)
                traci.setOrder(self.client_order)
                self.connected = True
                version = traci.getVersion()
                step_length = traci.simulation.getDeltaT()
                logging.info(
                    "Connected to SUMO %s.%s, step length %.4fs, client order %s",
                    version[0],
                    version[1],
                    step_length,
                    self.client_order,
                )
                return True
            except (ConnectionRefusedError, traci.exceptions.TraCIException) as exc:
                logging.warning(
                    "TraCI connection attempt %d/%d failed: %s",
                    attempt,
                    self.num_retries,
                    exc,
                )
                time.sleep(self.retry_interval)

        logging.error("Could not connect to external SUMO TraCI server")
        return False

    def tick(self) -> bool:
        if not self.connected:
            return False

        try:
            previous = set(traci.vehicle.getIDList())
            traci.simulationStep()
            current = set(traci.vehicle.getIDList())
            self.spawned_actors = current - previous
            self.destroyed_actors = previous - current
            return True
        except traci.exceptions.FatalTraCIError as exc:
            logging.error("SUMO TraCI connection closed or failed: %s", exc)
            self.connected = False
            return False

    def close(self) -> None:
        if not self.connected:
            return
        try:
            traci.close(False)
        except traci.exceptions.FatalTraCIError:
            pass
        finally:
            self.connected = False


def vehicle_exists(veh_id: str) -> bool:
    return veh_id in traci.vehicle.getIDList()


def physical_x(veh_id: str) -> float:
    if not vehicle_exists(veh_id):
        return float("nan")
    return traci.vehicle.getPosition(veh_id)[0]


def lat_pos(veh_id: str) -> float:
    if not vehicle_exists(veh_id):
        return float("nan")
    return traci.vehicle.getLateralLanePosition(veh_id)


def set_speed(veh_id: str, speed: float) -> None:
    if vehicle_exists(veh_id):
        traci.vehicle.setSpeed(veh_id, speed)


def move_lateral_toward(veh_id: str, target: float, max_step: float = LATERAL_STEP) -> bool:
    if not vehicle_exists(veh_id):
        return False

    current = lat_pos(veh_id)
    offset = target - current
    if abs(offset) <= 0.08:
        return True

    limited_offset = max(-max_step, min(max_step, offset))
    traci.vehicle.changeSublane(veh_id, limited_offset)
    return False


def configure_vehicle(veh_id: str) -> None:
    try:
        traci.vehicle.setLaneChangeMode(veh_id, NATIVE_LANE_CHANGE_MODE)
        traci.vehicle.setSpeedMode(veh_id, NATIVE_SPEED_MODE)
        traci.vehicle.setSpeed(veh_id, -1.0)
    except traci.exceptions.TraCIException:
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


class YieldController:
    def __init__(self, hold_after_recovery: float):
        self.hold_after_recovery = hold_after_recovery
        self.state = WAITING_FOR_OMNET_RISK
        self.started_at: float | None = None
        self.configured: set[str] = set()
        self.priority_vehicle: str | None = None
        self.yielding_vehicle: str | None = None
        self.recovered_at: float | None = None

    def _is_red(self, veh_id: str) -> bool:
        try:
            color = traci.vehicle.getColor(veh_id)
        except traci.exceptions.TraCIException:
            return False
        return len(color) >= 3 and color[0] >= 250 and color[1] <= 5 and color[2] <= 5

    def _both_main_vehicles_marked_red(self) -> bool:
        return (
            vehicle_exists(WEST_EAST_MAIN)
            and vehicle_exists(EAST_WEST_MAIN)
            and self._is_red(WEST_EAST_MAIN)
            and self._is_red(EAST_WEST_MAIN)
        )

    def _configure_new_vehicles(self, ids: set[str]) -> None:
        for veh_id in ids - self.configured:
            configure_vehicle(veh_id)
            self.configured.add(veh_id)
            logging.info("Configured %s for manual sublane intervention", veh_id)

    def _hold_parked_vehicles(self) -> None:
        for veh_id in PARKED:
            if vehicle_exists(veh_id):
                set_speed(veh_id, 0.0)
                move_lateral_toward(veh_id, LOWER_WE_LAT)

    def _hold_main_vehicles_on_upper_before_risk(self) -> None:
        for veh_id in (WEST_EAST_MAIN, EAST_WEST_MAIN):
            if vehicle_exists(veh_id):
                move_lateral_toward(veh_id, upper_lateral(veh_id))

    def _start_intervention(self, current_time: float) -> None:
        if not self._both_main_vehicles_marked_red():
            return

        we_x = traci.vehicle.getPosition(WEST_EAST_MAIN)[0]
        ew_x = traci.vehicle.getPosition(EAST_WEST_MAIN)[0]
        priority = choose_priority_vehicle(we_x, ew_x)
        if priority is None:
            return

        self.priority_vehicle = priority
        self.yielding_vehicle = other_main_vehicle(priority)
        self.state = YIELDING_TO_LOWER
        logging.info(
            "[%5.1fs] OMNeT++ risk mark received; priority=%s yielding=%s",
            current_time,
            self.priority_vehicle,
            self.yielding_vehicle,
        )

    def _control_priority_vehicle(self) -> None:
        if self.priority_vehicle and vehicle_exists(self.priority_vehicle):
            move_lateral_toward(self.priority_vehicle, upper_lateral(self.priority_vehicle))
            set_speed(self.priority_vehicle, -1.0)

    def _control_yielding_vehicle(self, current_time: float) -> None:
        if not self.yielding_vehicle or not vehicle_exists(self.yielding_vehicle):
            return

        yielding_x = physical_x(self.yielding_vehicle)
        if self.state == YIELDING_TO_LOWER:
            move_lateral_toward(self.yielding_vehicle, lower_lateral(self.yielding_vehicle))
            if reached_wait_position(self.yielding_vehicle, yielding_x):
                set_speed(self.yielding_vehicle, 0.0)
                self.state = WAITING_BEHIND_PARKED
                logging.info("[%5.1fs] %s waiting behind parked vehicles", current_time, self.yielding_vehicle)
            else:
                set_speed(self.yielding_vehicle, YIELD_APPROACH_SPEED)

        elif self.state == WAITING_BEHIND_PARKED:
            move_lateral_toward(self.yielding_vehicle, lower_lateral(self.yielding_vehicle))
            set_speed(self.yielding_vehicle, 0.0)
            if self.priority_vehicle and not vehicle_exists(self.priority_vehicle):
                self.state = RETURNING_TO_UPPER
                logging.info("[%5.1fs] %s left the network; %s returning", current_time, self.priority_vehicle, self.yielding_vehicle)
            elif self.priority_vehicle and vehicle_exists(self.priority_vehicle):
                priority_x = physical_x(self.priority_vehicle)
                if priority_has_cleared(self.priority_vehicle, priority_x):
                    self.state = RETURNING_TO_UPPER
                    logging.info("[%5.1fs] %s cleared bottleneck; %s returning", current_time, self.priority_vehicle, self.yielding_vehicle)

        elif self.state == RETURNING_TO_UPPER:
            reached_upper = move_lateral_toward(self.yielding_vehicle, upper_lateral(self.yielding_vehicle))
            if reached_upper:
                set_speed(self.yielding_vehicle, -1.0)
                self.state = RECOVERED
                self.recovered_at = current_time
                logging.info("[%5.1fs] %s returned to upper lane", current_time, self.yielding_vehicle)
            else:
                set_speed(self.yielding_vehicle, RETURN_SPEED)

        elif self.state == RECOVERED:
            move_lateral_toward(self.yielding_vehicle, upper_lateral(self.yielding_vehicle))
            set_speed(self.yielding_vehicle, -1.0)

    def step(self, current_time: float) -> str:
        if self.started_at is None:
            self.started_at = current_time
        ids = set(traci.vehicle.getIDList())
        self._configure_new_vehicles(ids)
        self._hold_parked_vehicles()
        if self.state == WAITING_FOR_OMNET_RISK:
            self._hold_main_vehicles_on_upper_before_risk()
            self._start_intervention(current_time)
        if self.state != WAITING_FOR_OMNET_RISK:
            self._control_priority_vehicle()
            self._control_yielding_vehicle(current_time)

        return self.state

    def finished(self, current_time: float) -> bool:
        if self.recovered_at is None:
            return False
        return current_time - self.recovered_at >= self.hold_after_recovery


def write_trace_header(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "state", "vehicle_id", "road", "lane", "x", "lateral", "speed"])


def _vehicle_snapshot(veh_id: str) -> list[str]:
    if not vehicle_exists(veh_id):
        return [veh_id, "", "", "", "", ""]

    try:
        road = traci.vehicle.getRoadID(veh_id)
        lane = traci.vehicle.getLaneID(veh_id)
        x_pos = traci.vehicle.getPosition(veh_id)[0]
        lateral = traci.vehicle.getLateralLanePosition(veh_id)
        speed = traci.vehicle.getSpeed(veh_id)
    except traci.exceptions.TraCIException:
        return [veh_id, "", "", "", "", ""]

    return [veh_id, road, lane, f"{x_pos:.3f}", f"{lateral:.3f}", f"{speed:.3f}"]


def append_trace(path: Path, current_time: float, controller: YieldController) -> None:
    tracked = [*sorted(PARKED), WEST_EAST_MAIN, EAST_WEST_MAIN]
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        for veh_id in tracked:
            writer.writerow([f"{current_time:.2f}", controller.state, *_vehicle_snapshot(veh_id)])


def run(args: argparse.Namespace) -> int:
    controller = YieldController(hold_after_recovery=args.hold_after_recovery)
    write_trace_header(args.trace)

    simulation = ExternalSumoClient(
        host=args.host,
        port=args.port,
        client_order=args.client_order,
        num_retries=args.retries,
        retry_interval=args.retry_interval,
    )
    if not simulation.connected:
        return 1

    last_trace_time = float("-inf")
    try:
        while simulation.connected and traci.simulation.getTime() <= args.end:
            if not simulation.tick():
                break

            current_time = traci.simulation.getTime()
            controller.step(current_time)

            if current_time - last_trace_time >= args.trace_interval - 1e-9:
                append_trace(args.trace, current_time, controller)
                last_trace_time = current_time

            if controller.finished(current_time):
                logging.info("[%5.1fs] scene11 yield scenario finished", current_time)
                break

        current_time = traci.simulation.getTime()
        logging.info("Final state: %s at t=%.2fs", controller.state, current_time)
        return 0
    finally:
        simulation.close()


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Second TraCI client for OMNeT++/SUMO scene11 bidirectional yield control."
    )
    parser.add_argument("--host", default="localhost", help="SUMO TraCI host started by OMNeT++/Veins.")
    parser.add_argument("--port", type=int, default=9999, help="Use the actual SUMO TraCI port for this run.")
    parser.add_argument("--client-order", type=int, default=2, help="This script should run after OMNeT++ client order 1.")
    parser.add_argument("--retries", type=int, default=60, help="TraCI connection retry count.")
    parser.add_argument("--retry-interval", type=float, default=1.0, help="Seconds between TraCI connection retries.")
    parser.add_argument("--end", type=float, default=80.0, help="Maximum simulation time to control.")
    parser.add_argument("--hold-after-recovery", type=float, default=42.0, help="Seconds to keep running after recovery.")
    parser.add_argument("--trace-interval", type=float, default=1.0, help="Seconds between CSV trace samples.")
    parser.add_argument("--trace", type=Path, default=DEFAULT_TRACE, help="CSV trace output path.")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    args = parse_args(sys.argv[1:] if argv is None else argv)
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
