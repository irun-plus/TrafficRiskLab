import argparse
import csv
import logging
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import traci  # pylint: disable=import-error


SCENE_DIR = Path(__file__).resolve().parent
DEFAULT_TRACE = SCENE_DIR / "risk_left_collision_omnet_trace.csv"
YELLOW = (255, 255, 0)
RED = (255, 0, 0)
SUMO_SPEED_MODE = 31
SUMO_LANE_CHANGE_MODE = 597


@dataclass(frozen=True)
class RiskPair:
    name: str
    left_id: str
    through_id: str
    left_lane: str
    through_lane: str
    left_margin: float = 20.0
    through_margin: float = 18.0
    left_speed: float = 10.0
    through_speed: float = 10.5
    release_delay: float = 0.30
    timeout: float = 9.0


RISK_PAIRS = [
    RiskPair(
        name="west_left_vs_north_through",
        left_id="risk_west_left_01",
        through_id="risk_north_through_01",
        left_lane="-0_4",
        through_lane="-2_3",
    ),
    RiskPair(
        name="north_left_vs_east_through",
        left_id="risk_north_left_01",
        through_id="risk_east_through_01",
        left_lane="-2_4",
        through_lane="1_3",
    ),
    RiskPair(
        name="east_left_vs_south_through",
        left_id="risk_east_left_01",
        through_id="risk_south_through_01",
        left_lane="1_4",
        through_lane="3_3",
    ),
    RiskPair(
        name="south_left_vs_west_through",
        left_id="risk_south_left_01",
        through_id="risk_west_through_01",
        left_lane="3_4",
        through_lane="-0_3",
    ),
]


class ExternalSumoClient:
    """TraCI client used as the second SUMO client after OMNeT++/Veins."""

    def __init__(self, host, port, client_order, num_retries, retry_interval):
        self.host = host
        self.port = port
        self.client_order = client_order
        self.num_retries = num_retries
        self.retry_interval = retry_interval
        self.connected = False
        self.spawned_actors = set()
        self.destroyed_actors = set()
        self._connect()

    def _connect(self):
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

    def tick(self):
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

    def close(self):
        if not self.connected:
            return
        try:
            traci.close(False)
        except traci.exceptions.FatalTraCIError:
            pass
        finally:
            self.connected = False


class PairController:
    def __init__(self, pair):
        self.pair = pair
        self.state = "pending"
        self.stage_time = None
        self.release_time = None
        self.collision_time = None
        self.intervention_time = None

    def _vehicle_exists(self, vid):
        return vid in traci.vehicle.getIDList()

    def _prepare_vehicle(self, vid, lane_id, margin):
        lane_length = traci.lane.getLength(lane_id)
        pos = max(0.0, lane_length - margin)
        traci.vehicle.setSpeedMode(vid, 0)
        traci.vehicle.setLaneChangeMode(vid, 0)
        traci.vehicle.setTau(vid, 0.1)
        traci.vehicle.setMinGap(vid, 0.0)
        traci.vehicle.setDecel(vid, 1.0)
        traci.vehicle.setMaxSpeed(vid, 25.0)
        traci.vehicle.setColor(vid, YELLOW)
        traci.vehicle.moveTo(vid, lane_id, pos)
        traci.vehicle.setSpeed(vid, 0.0)

    def _release_vehicle(self, vid, speed):
        traci.vehicle.setSpeedMode(vid, 0)
        traci.vehicle.setLaneChangeMode(vid, 0)
        traci.vehicle.setMaxSpeed(vid, 25.0)
        traci.vehicle.setSpeed(vid, speed)

    def _pair_collided(self, collisions):
        target = {self.pair.left_id, self.pair.through_id}
        for collision in collisions:
            collider = getattr(collision, "collider", None)
            victim = getattr(collision, "victim", None) or getattr(collision, "collidee", None)
            if {collider, victim} == target:
                return True
        return False

    def step(self, current_time, collisions, sumo_controlled=None):
        sumo_controlled = sumo_controlled or set()

        if self.state in {"collided", "missed", "intervened"}:
            return self.state

        if self._pair_collided(collisions):
            self.state = "collided"
            self.collision_time = current_time
            logging.info(
                "[COLLISION] %s at t=%.2fs: %s <-> %s",
                self.pair.name,
                current_time,
                self.pair.left_id,
                self.pair.through_id,
            )
            return self.state

        left_exists = self._vehicle_exists(self.pair.left_id)
        through_exists = self._vehicle_exists(self.pair.through_id)

        if self.state == "pending":
            if not (left_exists and through_exists):
                return self.state
            try:
                self._prepare_vehicle(self.pair.left_id, self.pair.left_lane, self.pair.left_margin)
                self._prepare_vehicle(self.pair.through_id, self.pair.through_lane, self.pair.through_margin)
            except traci.TraCIException as exc:
                logging.warning("[STAGE RETRY] %s: %s", self.pair.name, exc)
                return self.state

            self.stage_time = current_time
            self.release_time = current_time + self.pair.release_delay
            self.state = "staged"
            logging.info("[STAGED] %s at t=%.2fs", self.pair.name, current_time)
            return self.state

        if self.state == "staged":
            if current_time < self.release_time:
                for vid in (self.pair.left_id, self.pair.through_id):
                    if self._vehicle_exists(vid):
                        traci.vehicle.setSpeed(vid, 0.0)
                return self.state
            self.state = "released"
            logging.info("[RELEASED] %s at t=%.2fs", self.pair.name, current_time)

        if self.state == "released":
            if not (left_exists and through_exists):
                self.state = "intervened" if self.intervention_time is not None else "missed"
                if self.state == "missed":
                    logging.warning("[MISSED] %s: a target vehicle left the simulation", self.pair.name)
                return self.state

            if self.pair.left_id in sumo_controlled or self.pair.through_id in sumo_controlled:
                if self.intervention_time is None:
                    self.intervention_time = current_time
                    logging.info("[INTERVENED] %s at t=%.2fs: SUMO control returned for at least one target vehicle",
                                 self.pair.name, current_time)

            if self.pair.left_id not in sumo_controlled:
                self._release_vehicle(self.pair.left_id, self.pair.left_speed)
            if self.pair.through_id not in sumo_controlled:
                self._release_vehicle(self.pair.through_id, self.pair.through_speed)

            if self.stage_time is not None and current_time - self.stage_time > self.pair.timeout:
                if self.intervention_time is not None:
                    self.state = "intervened"
                    logging.info("[INTERVENED] %s: no collision after SUMO control return", self.pair.name)
                else:
                    self.state = "missed"
                    logging.warning("[MISSED] %s: no target collision within %.1fs", self.pair.name, self.pair.timeout)

        return self.state


class RedInterveneController:
    """Release vehicles back to SUMO once OMNeT++ marks them red."""

    def __init__(self, target_ids, release_after=3.0):
        self.target_ids = set(target_ids)
        self.release_after = release_after
        self.release_at = {}
        self.sumo_controlled = set()

    def _vehicle_exists(self, vid):
        return vid in traci.vehicle.getIDList()

    def _is_red(self, vid):
        try:
            color = traci.vehicle.getColor(vid)
        except traci.TraCIException:
            return False
        return len(color) >= 3 and color[0] >= 250 and color[1] <= 5 and color[2] <= 5

    def _return_to_sumo_control(self, vid, current_time):
        traci.vehicle.setSpeedMode(vid, SUMO_SPEED_MODE)
        traci.vehicle.setLaneChangeMode(vid, SUMO_LANE_CHANGE_MODE)
        traci.vehicle.setTau(vid, 0.3)
        traci.vehicle.setMinGap(vid, 2.5)
        traci.vehicle.setDecel(vid, 4.5)
        traci.vehicle.setSpeed(vid, -1)
        self.sumo_controlled.add(vid)
        self.release_at[vid] = current_time + self.release_after
        logging.info("[RED INTERVENE] %s is red at t=%.2fs; returned longitudinal/lane-change control to SUMO",
                     vid, current_time)

    def apply(self, current_time):
        for vid in list(self.target_ids):
            if not self._vehicle_exists(vid):
                self.release_at.pop(vid, None)
                self.sumo_controlled.discard(vid)
                continue

            release_time = self.release_at.get(vid)
            if release_time is not None and current_time >= release_time:
                try:
                    traci.vehicle.setColor(vid, YELLOW)
                except traci.TraCIException:
                    pass
                self.release_at.pop(vid, None)
                continue

            if vid not in self.sumo_controlled and self._is_red(vid):
                try:
                    self._return_to_sumo_control(vid, current_time)
                except traci.TraCIException as exc:
                    logging.warning("[RED INTERVENE] failed to return %s to SUMO control: %s", vid, exc)


def write_trace_header(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "pair", "state", "left_id", "through_id", "left_lane", "through_lane",
                         "sumo_controlled"])


def append_trace(path, current_time, controllers):
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        for controller in controllers:
            pair = controller.pair
            left_lane = traci.vehicle.getLaneID(pair.left_id) if pair.left_id in traci.vehicle.getIDList() else ""
            through_lane = traci.vehicle.getLaneID(pair.through_id) if pair.through_id in traci.vehicle.getIDList() else ""
            controlled = []
            if pair.left_id in getattr(controller, "sumo_controlled_snapshot", set()):
                controlled.append(pair.left_id)
            if pair.through_id in getattr(controller, "sumo_controlled_snapshot", set()):
                controlled.append(pair.through_id)
            writer.writerow([
                f"{current_time:.2f}",
                pair.name,
                controller.state,
                pair.left_id,
                pair.through_id,
                left_lane,
                through_lane,
                "|".join(controlled),
            ])


def run(args):
    controllers = [PairController(pair) for pair in RISK_PAIRS]
    target_ids = {vid for pair in RISK_PAIRS for vid in (pair.left_id, pair.through_id)}
    red_controller = RedInterveneController(target_ids, release_after=args.red_hold)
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

    try:
        while simulation.connected and traci.simulation.getTime() <= args.end:
            current_time = traci.simulation.getTime()
            collisions = traci.simulation.getCollisions()
            sumo_controlled = set(red_controller.sumo_controlled)

            for controller in controllers:
                controller.sumo_controlled_snapshot = sumo_controlled
                controller.step(current_time, collisions, sumo_controlled)

            if int(current_time * 10) % 10 == 0:
                append_trace(args.trace, current_time, controllers)

            if not simulation.tick():
                break
            red_controller.apply(traci.simulation.getTime())

        collisions = traci.simulation.getCollisions()
        sumo_controlled = set(red_controller.sumo_controlled)
        for controller in controllers:
            controller.sumo_controlled_snapshot = sumo_controlled
            controller.step(traci.simulation.getTime(), collisions, sumo_controlled)

        collided = sum(1 for controller in controllers if controller.state == "collided")
        intervened = sum(1 for controller in controllers if controller.state == "intervened")
        logging.info("Summary: %d/%d target pairs collided, %d/%d target pairs intervened",
                     collided, len(controllers), intervened, len(controllers))
        for controller in controllers:
            logging.info(
                "  %-32s state=%s collision_time=%s intervention_time=%s",
                controller.pair.name,
                controller.state,
                "NA" if controller.collision_time is None else f"{controller.collision_time:.2f}",
                "NA" if controller.intervention_time is None else f"{controller.intervention_time:.2f}",
            )
        return 0 if collided + intervened == len(controllers) else 2
    finally:
        simulation.close()


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Second TraCI client for OMNeT++/SUMO scene12 left-turn collision injection."
    )
    parser.add_argument("--host", default="localhost", help="SUMO TraCI host started by OMNeT++/Veins.")
    parser.add_argument("--port", type=int, default=61556, help="SUMO TraCI port from simulation.sumo.cfg.")
    parser.add_argument("--client-order", type=int, default=2, help="This script should run after OMNeT++ client order 1.")
    parser.add_argument("--retries", type=int, default=60, help="TraCI connection retry count.")
    parser.add_argument("--retry-interval", type=float, default=1.0, help="Seconds between TraCI connection retries.")
    parser.add_argument("--end", type=float, default=140.0, help="Maximum simulation time to control.")
    parser.add_argument("--trace", type=Path, default=DEFAULT_TRACE, help="CSV trace output path.")
    parser.add_argument("--red-hold", type=float, default=3.0, help="Seconds to keep an intervened vehicle red before restoring yellow.")
    return parser.parse_args(argv)


def main(argv=None):
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    args = parse_args(sys.argv[1:] if argv is None else argv)
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
