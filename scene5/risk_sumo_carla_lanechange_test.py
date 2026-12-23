#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Enhanced lane-change risk test script for scene5.

This script keeps risk_sumo_carla.py unchanged and replaces only the lane-change
target selection logic. It is intended for testing a higher-frequency highway
accident bypass scenario: after an accident blocks a lane, a nearby vehicle in an
adjacent lane is selected only when its cut-in would create a low predicted TTC
with the selected ego vehicle.
"""

import argparse
import csv
import logging
import os
import time
from dataclasses import dataclass

import traci

from risk_sumo_carla import (
    AccidentScenario,
    BridgeHelper,
    CarlaSimulation,
    FrontVehicleSlowdownScenario,
    RedInterveneController,
    SimulationSynchronization,
    SumoSimulation,
    SumoToCarlaOnlySynchronization,
    detect_ttc_risk_vehicles_simple,
    select_av0,
    update_carla_spectator_to_sumo_vehicle,
)


@dataclass(frozen=True)
class VehicleSnapshot:
    vehicle_id: str
    edge_id: str
    lane_id: str
    lane_pos: float
    speed: float


@dataclass
class RiskEvent:
    event_id: int
    start_time: float
    ego_vehicle_id: str
    lane_change_vehicle_id: str
    observation_deadline: float
    risk_created: bool = True
    end_time: float = None
    resolved_successfully: bool = None
    failure_reason: str = ""
    collision_time: float = None
    ego_end_speed: float = None
    lane_change_end_speed: float = None


class RiskEventRecorder:
    """Record manufactured lane-change risk events and their resolution."""

    fieldnames = [
        "event_id",
        "start_time",
        "end_time",
        "ego_vehicle_id",
        "lane_change_vehicle_id",
        "risk_created",
        "resolved_successfully",
        "failure_reason",
        "collision_time",
        "ego_end_speed",
        "lane_change_end_speed",
    ]

    def __init__(self, output_file, observation_duration=8.0):
        self.output_file = output_file
        self.observation_duration = observation_duration
        self.events = {}
        self.completed_events = []
        self._next_event_id = 1
        self._file = None
        self._writer = None

        if output_file:
            output_dir = os.path.dirname(output_file)
            if output_dir:
                os.makedirs(output_dir, exist_ok=True)
            self._file = open(output_file, "w", newline="", encoding="utf-8")
            self._writer = csv.DictWriter(self._file, fieldnames=self.fieldnames)
            self._writer.writeheader()
            self._file.flush()

    def start_event(self, start_time, ego_vehicle_id, lane_change_vehicle_id):
        event = RiskEvent(
            event_id=self._next_event_id,
            start_time=start_time,
            ego_vehicle_id=ego_vehicle_id,
            lane_change_vehicle_id=lane_change_vehicle_id,
            observation_deadline=start_time + self.observation_duration,
        )
        self._next_event_id += 1
        self.events[event.event_id] = event
        logging.info(
            "[RISK EVENT START] id=%s ego=%s lane_change=%s t=%.2f",
            event.event_id,
            event.ego_vehicle_id,
            event.lane_change_vehicle_id,
            event.start_time,
        )
        return event

    def active_events(self):
        return [
            event for event in self.events.values()
            if event.resolved_successfully is None
        ]

    def finish_event(self, event_id, end_time, success, reason="", ego_speed=None, target_speed=None):
        event = self.events.get(event_id)
        if event is None or event.resolved_successfully is not None:
            return None

        event.end_time = end_time
        event.resolved_successfully = bool(success)
        event.failure_reason = "" if success else reason
        event.ego_end_speed = ego_speed
        event.lane_change_end_speed = target_speed
        self.completed_events.append(event)
        self._write_event(event)

        logging.info(
            "[RISK EVENT END] id=%s success=%s reason=%s",
            event.event_id,
            event.resolved_successfully,
            event.failure_reason or "normal_driving",
        )
        return event

    def mark_collision(self, event_id, collision_time):
        event = self.events.get(event_id)
        if event is None or event.resolved_successfully is not None:
            return None

        event.collision_time = collision_time
        return self.finish_event(event_id, collision_time, success=False, reason="collision")

    def rows(self):
        return [self._event_to_row(event) for event in self.completed_events]

    def close(self, end_time=None):
        for event in self.active_events():
            self.finish_event(
                event.event_id,
                end_time if end_time is not None else event.start_time,
                success=False,
                reason="simulation_ended_before_resolution",
            )
        if self._file:
            self._file.close()
            self._file = None
            self._writer = None

    def _write_event(self, event):
        if self._writer is None:
            return
        self._writer.writerow(self._event_to_row(event))
        self._file.flush()

    def _event_to_row(self, event):
        return {
            "event_id": str(event.event_id),
            "start_time": f"{event.start_time:.2f}",
            "end_time": "" if event.end_time is None else f"{event.end_time:.2f}",
            "ego_vehicle_id": event.ego_vehicle_id,
            "lane_change_vehicle_id": event.lane_change_vehicle_id,
            "risk_created": "1" if event.risk_created else "0",
            "resolved_successfully": "" if event.resolved_successfully is None else (
                "1" if event.resolved_successfully else "0"
            ),
            "failure_reason": event.failure_reason,
            "collision_time": "" if event.collision_time is None else f"{event.collision_time:.2f}",
            "ego_end_speed": "" if event.ego_end_speed is None else f"{event.ego_end_speed:.2f}",
            "lane_change_end_speed": "" if event.lane_change_end_speed is None else f"{event.lane_change_end_speed:.2f}",
        }


def has_time_to_observe_event(current_time, risk_end_time, observation_duration):
    if risk_end_time is None:
        return True
    return current_time + observation_duration <= risk_end_time


def _lane_index(lane_id):
    try:
        return int(str(lane_id).rsplit("_", 1)[1])
    except (IndexError, TypeError, ValueError):
        return None


def choose_lane_change_target(ego, candidates, target_ttc=3.0, min_gap=6.0, max_gap=45.0):
    """
    Select an adjacent-lane vehicle whose cut-in ahead of ego is predicted to
    create the lowest TTC.

    The function intentionally favors front cut-ins. Rear vehicles can be risky,
    but they represent a different scenario from the common highway bypass case:
    a vehicle ahead/side-ahead cuts into the ego lane and forces ego to close in.
    """
    ego_lane_index = _lane_index(ego.lane_id)
    if ego_lane_index is None or ego.speed <= 0:
        return None

    best = None
    best_ttc = None

    for candidate in candidates:
        candidate_lane_index = _lane_index(candidate.lane_id)
        if candidate_lane_index is None:
            continue
        if candidate.edge_id != ego.edge_id:
            continue
        if abs(candidate_lane_index - ego_lane_index) != 1:
            continue

        longitudinal_gap = candidate.lane_pos - ego.lane_pos
        if longitudinal_gap < min_gap or longitudinal_gap > max_gap:
            continue

        closing_speed = ego.speed - candidate.speed
        if closing_speed <= 0:
            continue

        predicted_ttc = longitudinal_gap / closing_speed
        if predicted_ttc > target_ttc:
            continue

        if best_ttc is None or predicted_ttc < best_ttc:
            best = candidate
            best_ttc = predicted_ttc

    return best


def get_vehicle_snapshot(vehicle_id):
    return VehicleSnapshot(
        vehicle_id=vehicle_id,
        edge_id=traci.vehicle.getRoadID(vehicle_id),
        lane_id=traci.vehicle.getLaneID(vehicle_id),
        lane_pos=traci.vehicle.getLanePosition(vehicle_id),
        speed=traci.vehicle.getSpeed(vehicle_id),
    )


class EnhancedLaneChangeScenario:
    """Force an adjacent vehicle to cut into ego's lane when predicted TTC is low."""

    def __init__(self, ego_vehicle_id, start_time, end_time,
                 target_ttc=3.0, min_gap=6.0, max_gap=45.0,
                 lane_change_duration=3.0):
        self.ego_vehicle_id = ego_vehicle_id
        self.start_time = start_time
        self.end_time = end_time
        self.target_ttc = target_ttc
        self.min_gap = min_gap
        self.max_gap = max_gap
        self.lane_change_duration = lane_change_duration
        self.lane_change_done = False
        self.target_vehicle_id = None

    def execute(self, current_time, accident_vehicles=()):
        if self.lane_change_done or not (self.start_time <= current_time <= self.end_time):
            return False
        if self.ego_vehicle_id not in traci.vehicle.getIDList():
            return False

        accident_set = set(accident_vehicles or ())
        try:
            ego = get_vehicle_snapshot(self.ego_vehicle_id)
            candidates = [
                get_vehicle_snapshot(vehicle_id)
                for vehicle_id in traci.vehicle.getIDList()
                if vehicle_id != self.ego_vehicle_id and vehicle_id not in accident_set
            ]
            target = choose_lane_change_target(
                ego,
                candidates,
                target_ttc=self.target_ttc,
                min_gap=self.min_gap,
                max_gap=self.max_gap,
            )
        except Exception as exc:
            logging.debug("enhanced lane-change target selection failed: %s", exc)
            return False

        if target is None:
            return False

        ego_lane_index = _lane_index(ego.lane_id)
        target_lane_index = _lane_index(target.lane_id)
        if ego_lane_index is None or target_lane_index is None:
            return False

        try:
            traci.vehicle.setSpeedMode(target.vehicle_id, 0)
            traci.vehicle.setLaneChangeMode(target.vehicle_id, 0)
            traci.vehicle.setMaxSpeedLat(target.vehicle_id, 3.5)
            traci.vehicle.changeLane(target.vehicle_id, ego_lane_index, self.lane_change_duration)

            sublane_direction = -3.5 if target_lane_index > ego_lane_index else 3.5
            traci.vehicle.changeSublane(target.vehicle_id, sublane_direction)
            traci.vehicle.setColor(target.vehicle_id, (0, 255, 0))

            self.target_vehicle_id = target.vehicle_id
            self.lane_change_done = True
            logging.info(
                "[ENHANCED LANE CHANGE] ego=%s target=%s gap=%.1fm ego_v=%.1fm/s target_v=%.1fm/s",
                ego.vehicle_id,
                target.vehicle_id,
                target.lane_pos - ego.lane_pos,
                ego.speed,
                target.speed,
            )
            return True
        except Exception as exc:
            logging.debug("enhanced lane-change execution failed: %s", exc)
            return False


class EnhancedRiskController:
    """Risk controller variant using TTC-aware lane-change target selection."""

    def __init__(self,
                 accident_start=10.0,
                 accident_end=180.0,
                 cycle_period=6.0,
                 active_duration=8.0,
                 ttc_check_period=1.0,
                 ttc_threshold=3.0,
                 lane_change_target_ttc=3.0,
                 lane_change_min_gap=6.0,
                 lane_change_max_gap=45.0,
                 event_output_file=None,
                 event_observation_duration=8.0,
                 event_min_success_speed=0.5,
                 risk_end_time=None,
                 gui_track=True):
        self.accident_scenario = AccidentScenario(start_time=accident_start, end_time=accident_end)
        self.av0_vehicle = None
        self.current_risk_scenario = None

        self.cycle_period = cycle_period
        self.active_duration = active_duration
        self.ttc_check_period = ttc_check_period
        self.ttc_threshold = ttc_threshold
        self.lane_change_target_ttc = lane_change_target_ttc
        self.lane_change_min_gap = lane_change_min_gap
        self.lane_change_max_gap = lane_change_max_gap
        self.event_observation_duration = event_observation_duration
        self.event_min_success_speed = event_min_success_speed
        self.risk_end_time = risk_end_time
        self.gui_track = gui_track

        self.last_selection_time = -1e9
        self.last_ttc_check_time = -1e9

        self.accident_edge = None
        self.accident_lane_pos = 0.0
        self.collided = {}
        self.red_controller = RedInterveneController()
        self.event_recorder = RiskEventRecorder(
            event_output_file,
            observation_duration=event_observation_duration,
        )

    def before_step(self, current_time):
        if self.accident_scenario.accident_created and self.accident_edge is None:
            try:
                veh1, veh2 = self.accident_scenario.accident_vehicles
                pos1 = traci.vehicle.getLanePosition(veh1)
                pos2 = traci.vehicle.getLanePosition(veh2)
                self.accident_lane_pos = min(pos1, pos2)
                self.accident_edge = traci.vehicle.getRoadID(veh1)
                logging.info("accident location: %s @ %.1fm", self.accident_edge, self.accident_lane_pos)
            except Exception:
                pass

        if current_time > 20 and (current_time - self.last_ttc_check_time) >= self.ttc_check_period:
            self.last_ttc_check_time = current_time
            risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=self.ttc_threshold)
            if self.accident_edge:
                filtered_pairs = []
                for ego_id, front_id, ttc in risky_pairs:
                    try:
                        if (traci.vehicle.getRoadID(ego_id) == self.accident_edge and
                                self.accident_lane_pos - 400 <= traci.vehicle.getLanePosition(ego_id) <= self.accident_lane_pos + 200):
                            filtered_pairs.append((ego_id, front_id, ttc))
                    except Exception:
                        continue
                risky_pairs = filtered_pairs

            for ego_id, front_id, ttc in risky_pairs:
                if ego_id == self.av0_vehicle:
                    logging.warning("[TTC RISK] t=%.1fs %s -> %s, TTC=%.2fs",
                                    current_time, ego_id, front_id, ttc)

        self.accident_scenario.execute(current_time)

        if self.av0_vehicle and self.current_risk_scenario:
            if isinstance(self.current_risk_scenario, EnhancedLaneChangeScenario):
                if not has_time_to_observe_event(
                        current_time,
                        self.risk_end_time,
                        self.event_observation_duration):
                    logging.info(
                        "skip lane-change risk creation near simulation end: t=%.2f end=%.2f observation=%.2f",
                        current_time,
                        self.risk_end_time,
                        self.event_observation_duration,
                    )
                    try:
                        traci.vehicle.setSpeedMode(self.av0_vehicle, -1)
                        traci.vehicle.setSpeed(self.av0_vehicle, -1)
                        traci.vehicle.setLaneChangeMode(self.av0_vehicle, -1)
                        traci.vehicle.setColor(self.av0_vehicle, (255, 255, 0))
                    except Exception:
                        pass
                    self.current_risk_scenario = None
                    self.av0_vehicle = None
                else:
                    risk_created = self.current_risk_scenario.execute(
                        current_time,
                        accident_vehicles=self.accident_scenario.accident_vehicles,
                    )
                    if risk_created:
                        self.event_recorder.start_event(
                            start_time=current_time,
                            ego_vehicle_id=self.av0_vehicle,
                            lane_change_vehicle_id=self.current_risk_scenario.target_vehicle_id,
                        )
            else:
                self.current_risk_scenario.execute(current_time)

        if self.av0_vehicle and (current_time - self.last_selection_time) >= self.active_duration:
            try:
                traci.vehicle.setSpeedMode(self.av0_vehicle, -1)
                traci.vehicle.setSpeed(self.av0_vehicle, -1)
                traci.vehicle.setLaneChangeMode(self.av0_vehicle, -1)
                traci.vehicle.setColor(self.av0_vehicle, (255, 255, 0))
            except Exception:
                pass
            self.av0_vehicle = None
            self.current_risk_scenario = None

        if (self.accident_scenario.accident_created and
                (current_time - self.last_selection_time) >= self.cycle_period):
            new_av0 = select_av0(self.accident_scenario.accident_vehicles, current_time)
            if new_av0:
                self.av0_vehicle = new_av0
                self.last_selection_time = current_time
                logging.info("selected ego vehicle: %s @ t=%.1fs", self.av0_vehicle, current_time)

                try:
                    av0_lane = traci.vehicle.getLaneID(self.av0_vehicle)
                    same_lane_with_accident = False
                    for acc_veh in self.accident_scenario.accident_vehicles:
                        try:
                            if traci.vehicle.getLaneID(acc_veh) == av0_lane:
                                same_lane_with_accident = True
                                break
                        except Exception:
                            continue

                    if same_lane_with_accident:
                        self.current_risk_scenario = FrontVehicleSlowdownScenario(
                            ego_vehicle_id=self.av0_vehicle,
                            start_time=current_time,
                            end_time=current_time + 30,
                        )
                    else:
                        self.current_risk_scenario = EnhancedLaneChangeScenario(
                            ego_vehicle_id=self.av0_vehicle,
                            start_time=current_time,
                            end_time=current_time + 30,
                            target_ttc=self.lane_change_target_ttc,
                            min_gap=self.lane_change_min_gap,
                            max_gap=self.lane_change_max_gap,
                        )

                    if self.gui_track:
                        try:
                            traci.gui.trackVehicle("View #0", self.av0_vehicle)
                            traci.gui.setZoom("View #0", 2000.0)
                        except Exception:
                            pass

                except Exception as exc:
                    logging.error("risk scenario assignment failed: %s", exc)
                    self.av0_vehicle = None
                    self.current_risk_scenario = None

        self._handle_collisions()
        self._update_risk_event_resolution(current_time)

    def _handle_collisions(self):
        sim_t = traci.simulation.getTime()

        for collision in traci.simulation.getCollisions():
            vids = [
                getattr(collision, "collider", None),
                getattr(collision, "victim", None) or getattr(collision, "collidee", None),
            ]
            collision_vehicle_ids = set(v for v in vids if v)
            self._mark_risk_event_collision(collision_vehicle_ids, sim_t)

            for vid in set(v for v in vids if v):
                if vid in traci.vehicle.getIDList():
                    try:
                        if vid not in self.collided:
                            self.collided[vid] = [sim_t, traci.vehicle.getLanePosition(vid), False]

                        t0, pos0, moved = self.collided[vid]
                        traci.vehicle.setSpeedMode(vid, 0)
                        traci.vehicle.setLaneChangeMode(vid, 0)
                        traci.vehicle.setSpeed(vid, 0)

                        if (not moved) and (sim_t - t0 >= 0.1):
                            try:
                                lane_len = traci.lane.getLength("-2_0")
                                pos0 = max(0.0, min(pos0, max(0.0, lane_len - 0.1)))
                            except Exception:
                                pass
                            traci.vehicle.moveTo(vid, "-2_0", pos0)
                            traci.vehicle.changeSublane(vid, -3.5)
                            traci.vehicle.setColor(vid, (255, 255, 255))
                            self.collided[vid][2] = True
                    except Exception:
                        pass

    def after_step(self, current_time):
        for vid in traci.vehicle.getIDList():
            self.red_controller.apply(vid, current_time)

    def close(self):
        try:
            end_time = traci.simulation.getTime()
        except Exception:
            end_time = None
        self.event_recorder.close(end_time=end_time)

    def _mark_risk_event_collision(self, collision_vehicle_ids, collision_time):
        for event in self.event_recorder.active_events():
            event_pair = {event.ego_vehicle_id, event.lane_change_vehicle_id}
            if event_pair.issubset(collision_vehicle_ids):
                self.event_recorder.mark_collision(event.event_id, collision_time)

    def _update_risk_event_resolution(self, current_time):
        for event in self.event_recorder.active_events():
            if current_time < event.observation_deadline:
                continue

            ego_exists = event.ego_vehicle_id in traci.vehicle.getIDList()
            target_exists = event.lane_change_vehicle_id in traci.vehicle.getIDList()
            if not ego_exists or not target_exists:
                self.event_recorder.finish_event(
                    event.event_id,
                    current_time,
                    success=False,
                    reason="vehicle_missing",
                )
                continue

            try:
                ego_speed = traci.vehicle.getSpeed(event.ego_vehicle_id)
                target_speed = traci.vehicle.getSpeed(event.lane_change_vehicle_id)
            except Exception:
                self.event_recorder.finish_event(
                    event.event_id,
                    current_time,
                    success=False,
                    reason="state_unavailable",
                )
                continue

            if ego_speed > self.event_min_success_speed and target_speed > self.event_min_success_speed:
                self.event_recorder.finish_event(
                    event.event_id,
                    current_time,
                    success=True,
                    reason="normal_driving",
                    ego_speed=ego_speed,
                    target_speed=target_speed,
                )
            else:
                self.event_recorder.finish_event(
                    event.event_id,
                    current_time,
                    success=False,
                    reason="not_normal_driving",
                    ego_speed=ego_speed,
                    target_speed=target_speed,
                )


def run(args):
    sumo_simulation = SumoSimulation(
        args.sumo_cfg_file,
        args.step_length,
        args.sumo_host,
        args.sumo_port,
        args.sumo_gui,
        args.client_order,
    )

    carla_simulation = CarlaSimulation(
        args.carla_host,
        args.carla_port,
        args.step_length,
    )

    BridgeHelper.blueprint_library = carla_simulation.world.get_blueprint_library()
    synchronization_cls = SimulationSynchronization if args.bidirectional else SumoToCarlaOnlySynchronization
    synchronization = synchronization_cls(
        sumo_simulation,
        carla_simulation,
        args.tls_manager,
        args.sync_vehicle_color,
        args.sync_vehicle_lights,
    )

    risk_controller = EnhancedRiskController(
        accident_start=args.accident_start,
        accident_end=args.accident_end,
        cycle_period=args.cycle_period,
        active_duration=args.active_duration,
        ttc_check_period=args.ttc_check_period,
        ttc_threshold=args.ttc_threshold,
        lane_change_target_ttc=args.lane_change_target_ttc,
        lane_change_min_gap=args.lane_change_min_gap,
        lane_change_max_gap=args.lane_change_max_gap,
        event_output_file=args.event_output,
        event_observation_duration=args.event_observation_duration,
        event_min_success_speed=args.event_min_success_speed,
        risk_end_time=args.risk_end_time,
        gui_track=(not args.no_gui_track),
    )

    try:
        logging.info("start enhanced lane-change SUMO + CARLA risk test")
        while traci.simulation.getTime() < args.risk_end_time:
            start_wall = time.time()

            current_time = traci.simulation.getTime()
            risk_controller.before_step(current_time)

            synchronization.tick()

            update_carla_spectator_to_sumo_vehicle(
                synchronization,
                carla_simulation.world,
                risk_controller.av0_vehicle,
            )

            current_time = traci.simulation.getTime()
            risk_controller.after_step(current_time)

            elapsed = time.time() - start_wall
            if elapsed < args.step_length:
                time.sleep(args.step_length - elapsed)

    except KeyboardInterrupt:
        logging.info("user interrupted simulation")
    except Exception as exc:
        logging.exception("enhanced lane-change simulation failed: %s", exc)
    finally:
        logging.info("closing SUMO-CARLA synchronization")
        risk_controller.close()
        try:
            synchronization.close()
        except Exception as exc:
            logging.warning("failed to close synchronization: %s", exc)


def main():
    argparser = argparse.ArgumentParser(description=__doc__)
    argparser.add_argument(
        "sumo_cfg_file",
        nargs="?",
        default=r"inputs/scene5/simulation_carla.sumo.cfg",
        help="SUMO configuration file",
    )
    argparser.add_argument("--carla-host", default="127.0.0.1")
    argparser.add_argument("--carla-port", default=2000, type=int)
    argparser.add_argument("--sumo-host", default=None)
    argparser.add_argument("--sumo-port", default=None, type=int)
    argparser.add_argument("--sumo-gui", action="store_true")
    argparser.add_argument("--step-length", default=0.01, type=float)
    argparser.add_argument("--client-order", default=2, type=int)
    argparser.add_argument("--sync-vehicle-lights", action="store_true")
    argparser.add_argument("--sync-vehicle-color", action="store_true")
    argparser.add_argument("--sync-vehicle-all", action="store_true")
    argparser.add_argument("--tls-manager", choices=["none", "sumo", "carla"], default="none")
    argparser.add_argument("--bidirectional", action="store_true")
    argparser.add_argument("--risk-end-time", default=180.0, type=float)
    argparser.add_argument("--accident-start", default=10.0, type=float)
    argparser.add_argument("--accident-end", default=180.0, type=float)
    argparser.add_argument("--cycle-period", default=6.0, type=float)
    argparser.add_argument("--active-duration", default=10.0, type=float)
    argparser.add_argument("--ttc-check-period", default=1.0, type=float)
    argparser.add_argument("--ttc-threshold", default=3.0, type=float)
    argparser.add_argument("--lane-change-target-ttc", default=3.0, type=float)
    argparser.add_argument("--lane-change-min-gap", default=6.0, type=float)
    argparser.add_argument("--lane-change-max-gap", default=45.0, type=float)
    argparser.add_argument(
        "--event-output",
        default=os.path.join("sumo_data", f"risk_events_lanechange_{time.strftime('%Y%m%d-%H%M%S')}.csv"),
        help="CSV file for manufactured risk event records",
    )
    argparser.add_argument("--event-observation-duration", default=8.0, type=float)
    argparser.add_argument("--event-min-success-speed", default=0.5, type=float)
    argparser.add_argument("--no-gui-track", action="store_true")
    argparser.add_argument("--debug", action="store_true")

    args = argparser.parse_args()
    if args.sync_vehicle_all:
        args.sync_vehicle_lights = True
        args.sync_vehicle_color = True

    logging.basicConfig(
        format="%(asctime)s [%(levelname)s] %(message)s",
        level=logging.DEBUG if args.debug else logging.INFO,
        datefmt="%H:%M:%S",
    )

    run(args)


if __name__ == "__main__":
    main()
