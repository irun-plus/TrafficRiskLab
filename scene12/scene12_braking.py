"""Explicit red-warning braking for scene12; importing never connects to TraCI."""
import logging
import math
import xml.etree.ElementTree as ET


def load_braking_paths(net_path, events):
    """Read each planned incoming/internal/outgoing centerline, without TraCI."""
    net = ET.parse(net_path).getroot()
    lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
    links = {(c.get("from"), c.get("fromLane"), c.get("to")): c for c in net.findall("connection")}
    def shape(lane_id):
        return [tuple(map(float, point.split(",")[:2])) for point in lanes[lane_id].get("shape").split()]
    cached, paths = {}, {}
    for spec in events:
        for role in ("left", "through"):
            lane_id, outgoing = spec[role + "_lane"], spec[role + "_outgoing"]
            key = (lane_id, outgoing)
            if key not in cached:
                points = shape(lane_id)
                edge, index = lane_id.rsplit("_", 1)
                seen = set()
                while True:
                    link = links[(edge, index, outgoing)]
                    via = link.get("via")
                    if not via:
                        points.extend(shape(outgoing + "_" + link.get("toLane")))
                        break
                    if via in seen:
                        raise ValueError("cyclic internal connection in braking path")
                    seen.add(via)
                    points.extend(shape(via))
                    edge, index = via.rsplit("_", 1)
                cached[key] = tuple(points)
            paths[spec[role + "_id"]] = cached[key]
    return paths


def _distance_to_path(point, path):
    best = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        denominator = dx * dx + dy * dy
        t = (max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / denominator))
             if denominator else 0.0)
        best = min(best, math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy))
    return best


class WarningBrakeController:
    """Brake warned cars once, hold them, then release pairs sequentially.

    ``sumo_controlled`` is permanent ownership history, matching the original
    entry's injection guard. A resumed car must never be forced back to its
    risk-deployment speed. Geometry gates are conservative checks for the
    manifest's two paths, not a general collision-avoidance guarantee.
    """

    def __init__(self, events, api, decel=6.0, paths=None):
        self.decel = float(decel)
        if not math.isfinite(self.decel) or self.decel <= 0:
            raise ValueError("brake deceleration must be finite and positive")
        self.api = api
        self.paths = paths or {}
        self.events = {e["event_id"]: e for e in events}
        self.targets = {e[role + "_id"]: (e, role)
                        for e in events for role in ("left", "through")}
        self.sumo_controlled = set()
        self.states = {}
        self.cleared = set()
        self.closed_events = set()
        self.actions = []
        self.counts = {key: 0 for key in ("brake", "hold", "resume", "cleanup")}
        self.stop_speed = 0.1
        self.safety_margin = 1.0

    def configuration(self):
        return dict(policy="explicit_red_braking_v1", brake_decel_mps2=self.decel,
                    stop_speed_mps=self.stop_speed, clearance_margin_m=self.safety_margin,
                    safe_holder_check="route order and distance to full partner centerline using circumscribed radii",
                    release_rule="partner rear cleared outgoing edge; or partner held safely upstream",
                    scope="manifest risk vehicles only; joint mode only")

    def drain_actions(self):
        rows, self.actions = self.actions, []
        return rows

    def _record(self, vid, now, action, speed, duration=0.0, reason=""):
        spec, _ = self.targets[vid]
        row = dict(event_id=spec["event_id"], time=now, veh_id=vid, action=action,
                   speed_mps=speed, brake_decel_mps2=self.decel if action != "cleanup" else None,
                   duration_s=duration, reason=reason)
        self.actions.append(row)
        self.counts[action] += 1
        logging.info("[RED %s] event=%s vehicle=%s t=%.2f speed=%.3f duration=%.3f %s",
                     action.upper(), spec["event_id"], vid, now, speed, duration, reason)

    def _restore_model(self, vid, decel):
        vehicle = self.api.vehicle
        vehicle.setSpeedMode(vid, 31)
        vehicle.setLaneChangeMode(vid, 597)
        vehicle.setTau(vid, 0.3)
        vehicle.setMinGap(vid, 2.5)
        vehicle.setEmergencyDecel(vid, max(vehicle.getEmergencyDecel(vid), decel))
        vehicle.setDecel(vid, decel)

    def _brake(self, vid, now):
        speed = max(0.0, self.api.vehicle.getSpeed(vid))
        duration = max(float(self.api.simulation.getDeltaT()), speed / self.decel)
        self._restore_model(vid, self.decel)
        # slowDown replaces the previous speed timeline. Repeating it every
        # step would keep moving the stopping time into the future.
        self.api.vehicle.slowDown(vid, 0.0, duration)
        self.sumo_controlled.add(vid)
        self.states[vid] = "braking"
        self._record(vid, now, "brake", speed, duration, "red_warning")

    def _has_cleared(self, vid, ids):
        if vid in self.cleared:
            return True
        if vid not in ids:
            return False
        spec, role = self.targets[vid]
        vehicle = self.api.vehicle
        clear = (vehicle.getRoadID(vid) == spec[role + "_outgoing"] and
                 vehicle.getLanePosition(vid) >= spec["clear_distance_m"] + vehicle.getLength(vid))
        if clear:
            self.cleared.add(vid)
        return clear

    def _safe_holder(self, vid, partner, ids):
        if vid not in ids or partner not in ids or self.states.get(vid) != "holding":
            return False
        spec, role = self.targets[vid]
        vehicle = self.api.vehicle
        if vehicle.getSpeed(vid) > self.stop_speed or vehicle.getRoadID(vid) == spec[role + "_outgoing"]:
            return False
        distance = vehicle.getDrivingDistance(vid, spec[role + "_outgoing"], 0.0)
        if not math.isfinite(distance) or distance < 0:
            return False
        front_remaining = distance - (spec[role + "_internal_length"] - spec[role + "_conflict_distance"])
        if front_remaining < self.safety_margin:
            return False
        length, width = vehicle.getLength(vid), vehicle.getWidth(vid)
        radius = 0.5 * math.hypot(length, width)
        partner_radius = 0.5 * math.hypot(vehicle.getLength(partner), vehicle.getWidth(partner))
        angle = math.radians(90.0 - vehicle.getAngle(vid))
        x, y = vehicle.getPosition(vid)
        center = (x - length * 0.5 * math.cos(angle), y - length * 0.5 * math.sin(angle))
        point = spec["conflict_point"]
        # Check actual geometry as well as route order; arc length alone does
        # not bound Euclidean separation on a curved left-turn connection.
        required = radius + partner_radius + self.safety_margin
        path = self.paths.get(partner, ())
        return (len(path) >= 2 and
                math.hypot(center[0] - point[0], center[1] - point[1]) >= required and
                _distance_to_path(center, path) >= required)

    def _resume(self, vid, now, reason):
        self.api.vehicle.setSpeed(vid, -1)
        self.states[vid] = "resumed"
        self._record(vid, now, "resume", self.api.vehicle.getSpeed(vid), reason=reason)

    def apply(self, now):
        vehicle = self.api.vehicle
        ids = set(vehicle.getIDList())
        for vid, (spec, _) in self.targets.items():
            if vid not in ids or vid in self.sumo_controlled or spec["event_id"] in self.closed_events:
                continue
            color = vehicle.getColor(vid)
            if len(color) >= 3 and color[0] >= 250 and color[1] <= 5 and color[2] <= 5:
                self._brake(vid, now)
        for vid, phase in list(self.states.items()):
            if vid in ids and phase == "braking" and vehicle.getSpeed(vid) <= self.stop_speed:
                vehicle.setSpeed(vid, 0.0)
                self.states[vid] = "holding"
                self._record(vid, now, "hold", vehicle.getSpeed(vid), reason="stopped")
        for spec in self.events.values():
            left, through = spec["left_id"], spec["through_id"]
            for vid, partner in ((left, through), (through, left)):
                if vid in ids and self.states.get(vid) == "holding" and self._has_cleared(partner, ids):
                    self._resume(vid, now, "partner_rear_cleared")
            # Both cars may receive a warning. Avoid mutual waiting, but never
            # allow both to resume together while their paths still conflict.
            if all(self.states.get(vid) == "holding" for vid in (left, through)):
                for vid, partner in ((through, left), (left, through)):
                    if vid in ids and self._safe_holder(partner, vid, ids):
                        self._resume(vid, now, "partner_stopped_safely_upstream")
                        break

    def finish_event(self, event_id, now):
        """End injection for unwarned cars; do not cancel active safety holds."""
        self.closed_events.add(event_id)
        ids = set(self.api.vehicle.getIDList())
        spec = self.events[event_id]
        for role in ("left", "through"):
            vid = spec[role + "_id"]
            if vid in ids and vid not in self.sumo_controlled:
                self._restore_model(vid, 4.5)
                self.api.vehicle.setSpeed(vid, -1)
                self.sumo_controlled.add(vid)
                self._record(vid, now, "cleanup", self.api.vehicle.getSpeed(vid), reason="observation_window_ended")
