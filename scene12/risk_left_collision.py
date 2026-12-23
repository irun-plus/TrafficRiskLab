import argparse
import csv
import logging
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import traci  # pylint: disable=import-error

try:
    from sumolib import checkBinary  # pylint: disable=import-error
except ImportError:
    checkBinary = None


SCENE_DIR = Path(__file__).resolve().parent
ROU_DIR = SCENE_DIR / "collect_accident_data_rou"
DEFAULT_CONFIG = ROU_DIR / "simulation_left_collision.sumocfg"
DEFAULT_TRACE = ROU_DIR / "risk_left_collision_trace.csv"
YELLOW = (255, 255, 0)
DEFAULT_GUI_VIEW = "View #0"
DEFAULT_JUNCTION_CENTER = (198.73, 197.81)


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


class PairController:
    def __init__(self, pair):
        self.pair = pair
        self.state = "pending"
        self.stage_time = None
        self.release_time = None
        self.collision_time = None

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
        traci.vehicle.setColor(vid, YELLOW)
        traci.vehicle.setSpeed(vid, speed)

    def _pair_collided(self, collisions):
        target = {self.pair.left_id, self.pair.through_id}
        for collision in collisions:
            collider = getattr(collision, "collider", None)
            victim = getattr(collision, "victim", None) or getattr(collision, "collidee", None)
            if {collider, victim} == target:
                return True
        return False

    def step(self, current_time, collisions):
        if self.state in {"collided", "missed"}:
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
                self.state = "missed"
                logging.warning("[MISSED] %s: a target vehicle left the simulation", self.pair.name)
                return self.state

            self._release_vehicle(self.pair.left_id, self.pair.left_speed)
            self._release_vehicle(self.pair.through_id, self.pair.through_speed)

            if self.stage_time is not None and current_time - self.stage_time > self.pair.timeout:
                self.state = "missed"
                logging.warning("[MISSED] %s: no target collision within %.1fs", self.pair.name, self.pair.timeout)

        return self.state


def find_sumo_binary(gui=False):
    explicit = os.environ.get("SUMO_BINARY")
    if explicit:
        return explicit

    if checkBinary is not None:
        return checkBinary("sumo-gui" if gui else "sumo")

    return "sumo-gui" if gui else "sumo"


def start_or_connect(args):
    if args.external:
        traci.init(host=args.host, port=args.port, numRetries=args.retries)
        traci.setOrder(args.client_order)
        logging.info("Connected to external SUMO at %s:%s, client order=%s", args.host, args.port, args.client_order)
        return

    sumo_binary = args.sumo_binary or find_sumo_binary(gui=args.gui)
    command = [
        sumo_binary,
        "-c",
        str(args.config),
        "--duration-log.disable",
        "true",
        "--no-step-log",
        "true",
    ]
    if args.gui:
        command.append("--start")
    logging.info("Starting SUMO: %s", " ".join(command))
    traci.start(command)


def configure_gui_view(args):
    if not args.gui:
        return False

    try:
        view_id = args.gui_view
        if not view_id:
            gui_ids = traci.gui.getIDList()
            view_id = gui_ids[0] if gui_ids else DEFAULT_GUI_VIEW

        if args.gui_zoom > 0:
            traci.gui.setZoom(view_id, args.gui_zoom)

        traci.gui.setOffset(view_id, args.gui_offset_x, args.gui_offset_y)
        logging.info(
            "Configured SUMO GUI view: view=%s zoom=%.1f offset=(%.2f, %.2f)",
            view_id,
            args.gui_zoom,
            args.gui_offset_x,
            args.gui_offset_y,
        )
        return True
    except traci.TraCIException as exc:
        logging.warning("Could not configure SUMO GUI view: %s", exc)
        return False


def update_gui_tracking(args, tracking_active):
    if not args.gui or tracking_active or not args.gui_track:
        return tracking_active

    if args.gui_track not in traci.vehicle.getIDList():
        return tracking_active

    try:
        view_id = args.gui_view or DEFAULT_GUI_VIEW
        traci.gui.trackVehicle(view_id, args.gui_track)
        if args.gui_zoom > 0:
            traci.gui.setZoom(view_id, args.gui_zoom)
        logging.info("SUMO GUI is now tracking vehicle %s on %s", args.gui_track, view_id)
        return True
    except traci.TraCIException as exc:
        logging.warning("Could not track vehicle %s in SUMO GUI: %s", args.gui_track, exc)
        return tracking_active


def write_trace_header(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "pair", "state", "left_id", "through_id", "left_lane", "through_lane"])


def append_trace(path, current_time, controllers):
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        for controller in controllers:
            pair = controller.pair
            left_lane = traci.vehicle.getLaneID(pair.left_id) if pair.left_id in traci.vehicle.getIDList() else ""
            through_lane = traci.vehicle.getLaneID(pair.through_id) if pair.through_id in traci.vehicle.getIDList() else ""
            writer.writerow([
                f"{current_time:.2f}",
                pair.name,
                controller.state,
                pair.left_id,
                pair.through_id,
                left_lane,
                through_lane,
            ])


def run(args):
    controllers = [PairController(pair) for pair in RISK_PAIRS]
    write_trace_header(args.trace)
    start_or_connect(args)
    configure_gui_view(args)
    gui_tracking_active = False

    try:
        while traci.simulation.getTime() <= args.end:
            current_time = traci.simulation.getTime()
            collisions = traci.simulation.getCollisions()
            gui_tracking_active = update_gui_tracking(args, gui_tracking_active)

            for controller in controllers:
                controller.step(current_time, collisions)

            if int(current_time * 10) % 10 == 0:
                append_trace(args.trace, current_time, controllers)

            traci.simulationStep()

        collisions = traci.simulation.getCollisions()
        for controller in controllers:
            controller.step(traci.simulation.getTime(), collisions)

        collided = sum(1 for controller in controllers if controller.state == "collided")
        logging.info("Summary: %d/%d target pairs collided", collided, len(controllers))
        for controller in controllers:
            logging.info(
                "  %-32s state=%s collision_time=%s",
                controller.pair.name,
                controller.state,
                "NA" if controller.collision_time is None else f"{controller.collision_time:.2f}",
            )
        return 0 if collided == len(controllers) else 2
    finally:
        traci.close(False)


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Force four left-turn vs left-side through collision scenarios.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="SUMO configuration file.")
    parser.add_argument("--trace", type=Path, default=DEFAULT_TRACE, help="CSV trace output path.")
    parser.add_argument("--end", type=float, default=140.0, help="Maximum simulation time.")
    parser.add_argument("--gui", dest="gui", action="store_true", help="Launch sumo-gui instead of headless sumo.")
    parser.add_argument("--no-gui", dest="gui", action="store_false", help="Launch headless SUMO.")
    parser.set_defaults(gui=True)
    parser.add_argument("--gui-view", default=DEFAULT_GUI_VIEW, help="SUMO GUI view id to configure.")
    parser.add_argument("--gui-zoom", type=float, default=500.0, help="SUMO GUI zoom factor. Use 0 to keep SUMO default.")
    parser.add_argument("--gui-offset-x", type=float, default=DEFAULT_JUNCTION_CENTER[0], help="SUMO GUI center x coordinate.")
    parser.add_argument("--gui-offset-y", type=float, default=DEFAULT_JUNCTION_CENTER[1], help="SUMO GUI center y coordinate.")
    parser.add_argument("--gui-track", default="", help="Optional vehicle id to track once it appears, e.g. risk_west_left_01.")
    parser.add_argument("--sumo-binary", default=None, help="Explicit SUMO binary path.")
    parser.add_argument("--external", action="store_true", help="Connect to an already running SUMO TraCI server.")
    parser.add_argument("--host", default="localhost", help="External SUMO TraCI host.")
    parser.add_argument("--port", type=int, default=64625, help="External SUMO TraCI port.")
    parser.add_argument("--client-order", type=int, default=2, help="TraCI client order for external mode.")
    parser.add_argument("--retries", type=int, default=30, help="TraCI connection retries for external mode.")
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
