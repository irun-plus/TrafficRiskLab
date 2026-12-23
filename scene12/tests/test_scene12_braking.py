"""Controller behavior checks using an in-memory TraCI API, never a simulator."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
if importlib.util.find_spec("scene12_braking"):
    import scene12_braking as braking
else:
    braking = None


class MemoryVehicles:
    def __init__(self):
        self.cars = {vid: dict(speed=12.0, color=(255, 255, 0), road="incoming",
                              lane_pos=0.0, distance=35.0, pos=(-15.0, 0.0),
                              angle=90.0, length=4.0, width=2.0, emergency=9.0)
                     for vid in ("left", "through")}
        self.calls = []

    def getIDList(self): return list(self.cars)
    def getSpeed(self, vid): return self.cars[vid]["speed"]
    def getColor(self, vid): return self.cars[vid]["color"]
    def getRoadID(self, vid): return self.cars[vid]["road"]
    def getLanePosition(self, vid): return self.cars[vid]["lane_pos"]
    def getDrivingDistance(self, vid, edge, pos): return self.cars[vid]["distance"]
    def getPosition(self, vid): return self.cars[vid]["pos"]
    def getAngle(self, vid): return self.cars[vid]["angle"]
    def getLength(self, vid): return self.cars[vid]["length"]
    def getWidth(self, vid): return self.cars[vid]["width"]
    def getEmergencyDecel(self, vid): return self.cars[vid]["emergency"]

    def __getattr__(self, name):
        if name.startswith("set") or name == "slowDown":
            return lambda *args: self.calls.append((name,) + args)
        raise AttributeError(name)


class TestWarningBraking(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(braking, "explicit warning braking controller is not implemented")
        self.vehicle = MemoryVehicles()
        self.api = SimpleNamespace(vehicle=self.vehicle,
                                   simulation=SimpleNamespace(getDeltaT=lambda: 0.05))
        self.spec = dict(event_id=1, left_id="left", through_id="through",
                         left_outgoing="left_exit", through_outgoing="through_exit",
                         left_internal_length=30.0, through_internal_length=36.0,
                         left_conflict_distance=12.0, through_conflict_distance=16.0,
                         clear_distance_m=10.0, conflict_point=[0.0, 0.0])
        self.controller = braking.WarningBrakeController([self.spec], self.api)
        self.controller.paths = {vid: [(0.0, -50.0), (0.0, 50.0)] for vid in ("left", "through")}

    def red(self, *vids):
        for vid in vids:
            self.vehicle.cars[vid]["color"] = (255, 0, 0)

    def clear(self, vid):
        role = vid
        self.vehicle.cars[vid].update(road=self.spec[role + "_outgoing"], lane_pos=14.0)

    def test_no_warning_has_no_actuation(self):
        self.controller.apply(1.0)
        self.assertEqual(self.vehicle.calls, [])
        self.assertEqual(self.controller.sumo_controlled, set())

    def test_red_vehicle_receives_one_finite_ramp_not_an_instant_stop(self):
        self.red("through")
        self.controller.apply(1.0)
        self.assertIn(("setDecel", "through", 6.0), self.vehicle.calls)
        self.assertIn(("slowDown", "through", 0.0, 2.0), self.vehicle.calls)
        self.assertNotIn(("setSpeed", "through", 0.0), self.vehicle.calls)
        self.assertIn("through", self.controller.sumo_controlled)
        for now in (1.05, 1.1, 1.15):
            self.controller.apply(now)
        ramps = [c for c in self.vehicle.calls if c[0] == "slowDown"]
        self.assertEqual(len(ramps), 1, "do not restart the braking horizon every step")

    def test_deceleration_must_be_finite_positive(self):
        for decel in (0, -1, math.inf, math.nan):
            with self.subTest(decel=decel), self.assertRaises(ValueError):
                braking.WarningBrakeController([self.spec], self.api, decel=decel)

    def test_configurable_braking_respects_emergency_limit(self):
        self.controller = braking.WarningBrakeController([self.spec], self.api, decel=10.0)
        self.red("left")
        self.controller.apply(1.0)
        self.assertIn(("setEmergencyDecel", "left", 10.0), self.vehicle.calls)
        self.assertIn(("slowDown", "left", 0.0, 1.2), self.vehicle.calls)

    def test_stopped_vehicle_is_held_until_partner_rear_clears(self):
        self.red("through")
        self.controller.apply(1.0)
        self.vehicle.cars["through"]["speed"] = 0.0
        self.controller.apply(3.0)
        self.assertIn(("setSpeed", "through", 0.0), self.vehicle.calls)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.vehicle.cars["left"].update(road="left_exit", lane_pos=13.99)
        self.controller.apply(3.05)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.clear("left")
        self.controller.apply(3.1)
        self.assertIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.assertIn("through", self.controller.sumo_controlled)
        self.controller.apply(3.15)
        self.assertEqual(len([c for c in self.vehicle.calls if c[0] == "slowDown"]), 1)

    def test_both_red_do_not_release_until_one_is_safely_stopped(self):
        self.red("left", "through")
        self.controller.apply(1.0)
        self.assertFalse(any(c[0] == "setSpeed" and c[2] == -1 for c in self.vehicle.calls))
        for car in self.vehicle.cars.values():
            car["speed"] = 0.0
        self.controller.apply(3.0)
        resumes = [c for c in self.vehicle.calls if c[0] == "setSpeed" and c[2] == -1]
        self.assertEqual(resumes, [("setSpeed", "through", -1)])
        self.controller.apply(3.05)
        self.assertEqual([c for c in self.vehicle.calls if c[0] == "setSpeed" and c[2] == -1], resumes)
        self.clear("through")
        self.controller.apply(5.0)
        self.assertIn(("setSpeed", "left", -1), self.vehicle.calls)

    def test_safe_through_holder_can_release_left_car_inside_junction(self):
        self.red("through", "left")
        self.controller.apply(1.0)
        self.vehicle.cars["through"]["speed"] = 0.0
        self.vehicle.cars["left"].update(pos=(0.0, 0.0), distance=17.0)
        self.controller.apply(3.0)
        self.assertNotIn(("setSpeed", "left", -1), self.vehicle.calls)
        self.vehicle.cars["left"]["speed"] = 0.0
        self.controller.apply(3.05)
        self.assertIn(("setSpeed", "left", -1), self.vehicle.calls)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)

    def test_partner_already_clear_does_not_cancel_a_new_brake_in_same_step(self):
        self.clear("left")
        self.red("through")
        self.controller.apply(1.0)
        self.assertIn(("slowDown", "through", 0.0, 2.0), self.vehicle.calls)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.vehicle.cars["through"]["speed"] = 0.0
        self.controller.apply(3.0)
        self.assertIn(("setSpeed", "through", -1), self.vehicle.calls)

    def test_stationary_vehicle_inside_conflict_zone_cannot_enable_partner(self):
        self.red("through", "left")
        self.controller.apply(1.0)
        for car in self.vehicle.cars.values():
            car.update(speed=0.0, pos=(0.0, 0.0), distance=17.0)
        self.controller.apply(3.0)
        self.assertFalse(any(c[0] == "setSpeed" and c[2] == -1 for c in self.vehicle.calls))

    def test_invalid_route_distance_or_nearby_geometry_is_not_safe(self):
        self.red("through", "left")
        self.controller.apply(1.0)
        self.vehicle.cars["left"].update(speed=0.0, distance=-1073741824.0)
        self.controller.apply(3.0)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.vehicle.cars["left"].update(distance=35.0, pos=(-1.0, 0.0))
        self.controller.apply(3.05)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)

    def test_missing_partner_is_not_assumed_to_have_cleared(self):
        self.red("through")
        self.controller.apply(1.0)
        self.vehicle.cars.pop("left")
        self.vehicle.cars["through"]["speed"] = 0.0
        self.controller.apply(3.0)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)

    def test_far_from_intersection_is_insufficient_if_partner_path_passes_near_holder(self):
        self.red("through", "left")
        self.controller.apply(1.0)
        self.vehicle.cars["through"]["speed"] = 0.0
        # The through car's center is (-17, 0). The curved partner path may
        # approach it well before the nominal intersection at (0, 0).
        self.controller.paths["left"] = [(-17.0, -50.0), (-17.0, 0.0), (0.0, 0.0)]
        self.controller.apply(3.0)
        self.assertNotIn(("setSpeed", "left", -1), self.vehicle.calls)

    def test_unknown_partner_path_does_not_enable_mutual_wait_release(self):
        self.red("through", "left")
        self.controller.apply(1.0)
        self.vehicle.cars["through"]["speed"] = 0.0
        self.controller.paths = {}
        self.controller.apply(3.0)
        self.assertNotIn(("setSpeed", "left", -1), self.vehicle.calls)

    def test_window_end_keeps_warned_brakes_and_cleans_up_unwarned_vehicle(self):
        self.red("through")
        self.controller.apply(1.0)
        self.controller.finish_event(1, 12.0)
        self.assertIn(("setSpeed", "left", -1), self.vehicle.calls)
        self.assertNotIn(("setSpeed", "through", -1), self.vehicle.calls)
        self.assertEqual(len([c for c in self.vehicle.calls if c[0] == "slowDown"]), 1)
        actions = self.controller.drain_actions()
        self.assertEqual([a["veh_id"] for a in actions if a["action"] == "brake"], ["through"])
        self.assertEqual([a["veh_id"] for a in actions if a["action"] == "cleanup"], ["left"])
        self.assertEqual(self.controller.drain_actions(), [])

    def test_config_records_control_policy(self):
        config = self.controller.configuration()
        self.assertEqual(config["policy"], "explicit_red_braking_v1")
        self.assertEqual(config["brake_decel_mps2"], 6.0)
        self.assertEqual(config["stop_speed_mps"], 0.1)


if __name__ == "__main__":
    unittest.main()
