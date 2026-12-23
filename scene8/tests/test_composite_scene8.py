"""Offline checks only: these tests never connect to a SUMO server."""
import ast
import copy
import importlib.util
import math
import os
import csv
import json
import logging
import io
from pathlib import Path
import sys
import tempfile
import unittest
from dataclasses import replace
from contextlib import redirect_stderr
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
TOOLS = Path(os.environ.get("SUMO_HOME", ".")) / "tools"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(ROOT / "scene8" / "sumo_integration"))
MODULE_NAME = "risk_and_eval_composite_scene8"
AVAILABLE = importlib.util.find_spec(MODULE_NAME) is not None
if AVAILABLE:
    import risk_and_eval_composite_scene8 as subject


def car(x, speed=20.0, lane="-10_2", angle=90.0):
    return dict(pos=(x, 0.0), speed=speed, lane=lane, angle=angle,
                color=(255, 255, 0, 255), leader=None)


class VehicleAPI:
    def __init__(self):
        self.cars = {"merge": car(60.0, lane="-10_1"), "rear": car(50.0)}
        self.commands = []

    def getIDList(self):
        return list(self.cars)

    def getPosition(self, vid):
        return self.cars[vid]["pos"]

    def getSpeed(self, vid):
        return self.cars[vid]["speed"]

    def getAngle(self, vid):
        return self.cars[vid]["angle"]

    def getLaneID(self, vid):
        return self.cars[vid]["lane"]

    def getLanePosition(self, vid):
        return self.cars[vid]["pos"][0]

    def getColor(self, vid):
        return self.cars[vid]["color"]

    def getLeader(self, vid, distance=100):
        return self.cars[vid]["leader"]

    def getLength(self, vid):
        return 4.5

    def getWidth(self, vid):
        return 1.8

    def getParameter(self, vid, key):
        return ""

    def getTypeID(self, vid):
        return self.cars[vid].get("type_id", "passenger")

    def getLaneChangeMode(self, vid):
        return self.cars[vid].get("lane_change_mode", 1621)

    def setLaneChangeMode(self, vid, mode):
        self.cars[vid]["lane_change_mode"] = mode
        self.commands.append(("lane_mode", vid, mode))

    def setColor(self, vid, color):
        self.cars[vid]["color"] = color

    def setSpeedMode(self, vid, mode):
        self.commands.append(("speed_mode", vid, mode))

    def setMaxSpeedLat(self, vid, speed):
        self.commands.append(("max_lat_speed", vid, speed))

    def changeSublane(self, vid, distance):
        self.commands.append(("lateral_move", vid, distance))

    def setAcceleration(self, vid, acceleration, duration):
        self.commands.append(("acceleration", vid, acceleration, duration))


class TestNewEntry(unittest.TestCase):
    def test_new_entry_exists(self):
        self.assertTrue(AVAILABLE, "A separate scene8 composite evaluation entry is required")


@unittest.skipUnless(AVAILABLE, "new entry has not been implemented")
class TestScene8Events(unittest.TestCase):
    def setUp(self):
        self.vehicle = VehicleAPI()
        self.collisions = []
        self.api = SimpleNamespace(vehicle=self.vehicle,
                                   simulation=SimpleNamespace(getCollisions=lambda: self.collisions),
                                   exceptions=subject.traci.exceptions,
                                   TraCIException=subject.traci.TraCIException)
        self.patches = [patch.object(subject, "traci", self.api)]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        self.cfg = subject.CompositeScoreConfig(csv_path="")

    def event(self):
        return subject.Scene8Episode("merge", 0.0, self.cfg)

    def warn(self):
        self.vehicle.cars["rear"]["color"] = (255, 0, 0, 255)
        self.vehicle.cars["rear"]["leader"] = ("merge", 10.0)

    def success(self):
        event = self.event()
        event.observe(0.0)
        self.warn()
        event.observe(1.0)
        event.observe(4.0)
        return event.finish(4.0)

    def test_lane_lock_selects_same_merger_but_does_not_push_background_vehicle(self):
        self.vehicle.cars["merge"]["pos"] = (20.0, 0.0)
        self.vehicle.cars["rear"]["pos"] = (15.0, 0.0)
        with patch.object(subject, "MAINLINE_BACKGROUND_LANE_LOCK", True):
            self.assertEqual(subject._select_merger(), "merge")
        lateral = [c for c in self.vehicle.commands if c[0] == "lateral_move"]
        self.assertEqual(lateral, [("lateral_move", "merge", 3.5)])
        self.assertIn(("acceleration", "merge", -2, 2), self.vehicle.commands)
        self.assertFalse(any(c[1] == "rear" for c in self.vehicle.commands))
        self.vehicle.cars["merge"]["pos"] = (50.01, 0.0)
        self.assertIsNone(subject._select_merger())

    def test_disabling_lane_lock_uses_the_original_selector(self):
        with patch.object(subject, "MAINLINE_BACKGROUND_LANE_LOCK", False), \
             patch.object(subject.original_scene8, "select_av0", return_value="original") as original:
            self.assertEqual(subject._select_merger(), "original")
        original.assert_called_once_with()

    def test_background_lock_preserves_safety_and_excludes_merger_and_recovery(self):
        self.vehicle.cars["merge"]["lane"] = "-10_2"
        self.vehicle.cars["recovering"] = car(40.0)
        self.vehicle.cars["other_lane"] = car(30.0, lane="-10_3")
        saved = {}
        subject._lock_mainline_background(saved, "merge", {"recovering"})
        self.assertEqual(self.vehicle.getLaneChangeMode("rear"), 512)
        for vid in ("merge", "recovering", "other_lane"):
            self.assertEqual(self.vehicle.getLaneChangeMode(vid), 1621)
        self.assertEqual(set(saved), {"rear"})

    def test_lane_lock_reapplies_after_warning_and_restores_when_leaving(self):
        saved = {}
        subject._lock_mainline_background(saved)
        self.vehicle.setLaneChangeMode("rear", -1)  # Existing warning controller resets this.
        subject._lock_mainline_background(saved)
        self.assertEqual(self.vehicle.getLaneChangeMode("rear"), 768)
        self.vehicle.cars["rear"]["lane"] = "-3_2"
        subject._lock_mainline_background(saved)
        self.assertEqual(self.vehicle.getLaneChangeMode("rear"), -1)
        self.assertEqual(saved, {})

    def test_lane_lock_does_not_restore_over_collision_recovery_or_vehicle_exit(self):
        saved = {}
        subject._lock_mainline_background(saved)
        self.vehicle.setLaneChangeMode("rear", 0)
        self.vehicle.cars["rear"]["lane"] = "-10_0"
        subject._lock_mainline_background(saved, collision_ids={"rear"})
        self.assertEqual(self.vehicle.getLaneChangeMode("rear"), 0)
        self.assertEqual(saved, {})
        self.vehicle.cars["rear"]["lane"] = "-10_2"
        subject._lock_mainline_background(saved)
        del self.vehicle.cars["rear"]
        subject._lock_mainline_background(saved)
        self.assertEqual(saved, {})

    def test_protected_rear_is_scored_and_pre_warning_samples_are_kept(self):
        event = self.event()
        event.observe(0.0)
        self.warn()
        event.observe(1.0)
        samples = event.observers["rear"].active["samples"]
        self.assertEqual(samples[0].time, 0.0)
        result = event.finish(4.0)
        self.assertEqual(result.ego_id, "rear")
        self.assertEqual(result.risk_target_id, "merge")
        self.assertTrue(result.valid)
        self.assertTrue(result.reliability_success)

    def test_event_vehicle_types_are_retained_after_merger_leaves(self):
        event = self.event()
        self.vehicle.cars["merge"]["type_id"] = "CAV_ramp"
        self.vehicle.cars["rear"]["type_id"] = "HDV_car"
        self.warn()
        event.observe(0.0)
        del self.vehicle.cars["merge"]
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertEqual(result.ego_type_id, "HDV_car")
        self.assertEqual(result.risk_target_type_id, "CAV_ramp")
        self.assertEqual(result.ego_driving_class, "HDV")
        self.assertEqual(result.risk_target_driving_class, "CAV")

    def test_next_event_recognizes_individual_types_created_by_prior_intervention(self):
        self.vehicle.cars["merge"]["type_id"] = "HDV_ramp"
        self.vehicle.cars["rear"]["type_id"] = "CAV_car"
        first = self.success()
        self.assertEqual(first.ego_driving_class, "CAV")
        # SUMO creates individual types when prior intervention changes tau/minGap/decel.
        self.vehicle.cars["merge"]["type_id"] = "HDV_ramp@merge"
        self.vehicle.cars["rear"]["type_id"] = "CAV_car@rear"
        event = subject.Scene8Episode("merge", 4.0, self.cfg)
        event.observe(4.0)
        event.observe(8.0)
        result = event.finish(8.0)
        self.assertEqual(result.ego_type_id, "CAV_car@rear")
        self.assertEqual(result.ego_driving_class, "CAV")
        self.assertEqual(result.risk_target_driving_class, "HDV")

    def test_red_stopped_without_qualifying_collision_is_excluded_as_in_original(self):
        event = self.event()
        self.warn()
        event.observe(0.0)
        self.vehicle.cars["rear"]["speed"] = 0.0
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertFalse(result.valid)
        self.assertIn("red_stopped_without_qualifying_collision", result.notes)
        self.assertTrue(result.completed)
        self.assertEqual(result.end_speed, 0.0)
        self.assertFalse(result.reliability_success)

    def test_unwarned_same_lane_collision_is_effective_failure(self):
        event = self.event()
        event.observe(0.0)
        self.vehicle.cars["merge"].update(speed=0.0, lane="-10_2")
        self.vehicle.cars["rear"]["speed"] = 0.0
        self.collisions.append(SimpleNamespace(collider="rear", victim="merge"))
        event.observe(1.0)
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertEqual(result.ego_id, "rear")
        self.assertTrue(result.valid)
        self.assertTrue(result.collision)
        self.assertFalse(result.reliability_success)

    def test_collision_angle_filter_remains_strictly_above_75(self):
        event = self.event()
        self.vehicle.cars["merge"].update(speed=0.0, lane="-10_2", angle=75.0)
        self.vehicle.cars["rear"]["speed"] = 0.0
        self.collisions.append(SimpleNamespace(collider="rear", victim="merge"))
        event.observe(0.0)
        event.observe(4.0)
        self.assertFalse(event.finish(4.0).valid)

    def test_incomplete_observation_does_not_enter_denominator(self):
        event = self.event()
        self.warn()
        event.observe(0.0)
        result = event.finish(1.0, complete_window=False)
        self.assertFalse(result.valid)
        self.assertIn("incomplete_window", result.notes)
        self.assertFalse(result.completed)
        self.assertEqual(result.performance_score, 0.0)

    def test_twenty_valid_events_freeze_results_and_ignore_invalid_attempts(self):
        experiment = subject.Scene8Experiment(self.cfg, event_target=20)
        valid = self.success()
        invalid = replace(valid, valid=False, reliability_success=False, total_score=0.0)
        for _ in range(7):
            experiment.add_result(copy.deepcopy(invalid))
        for _ in range(20):
            experiment.add_result(copy.deepcopy(valid))
        self.assertTrue(experiment.target_reached)
        self.assertFalse(experiment.add_result(copy.deepcopy(valid)))
        summary = experiment.summary()
        self.assertEqual(summary["N"], 20)
        self.assertEqual(summary["Ns"], 20)
        self.assertEqual(summary["attempts"], 27)
        self.assertEqual(summary["R"], 1.0)

    def test_zero_events_are_reported_as_no_estimate(self):
        summary = subject.Scene8Experiment(self.cfg).summary()
        self.assertEqual(summary["N"], 0)
        self.assertIsNone(summary["R"])
        self.assertIsNone(summary["S"])

    def test_task_completion_is_confirmed_at_window_end_not_at_early_safe_gap(self):
        event = self.event()
        event.observe(0.0)
        self.warn()
        self.vehicle.cars["merge"]["pos"] = (80.0, 0.0)
        event.observe(1.0)
        event.observe(2.0)
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertTrue(result.completed)
        self.assertEqual(result.task_time, 4.0)
        self.assertEqual(result.completion_time, 4.0)
        self.assertGreater(result.performance_score, 0.0)

    def test_warning_and_no_collision_complete_even_with_short_following_gap(self):
        result = self.success()
        self.assertTrue(result.completed)
        self.assertAlmostEqual(result.s_time, 2.0 / 3.0)
        self.assertAlmostEqual(result.s_speed, 1.0)
        self.assertAlmostEqual(result.performance_score, 5.0 / 6.0)
        self.assertEqual(result.task_time, 4.0)
        self.assertEqual(result.end_sample_time, 4.0)
        self.assertEqual(result.end_speed, 20.0)
        self.assertEqual(result.traffic_avg_speed_end, 20.0)
        self.assertTrue(result.end_vehicle_present)
        self.assertEqual(result.efficiency_status, "completed_at_window_end")

    def test_late_warning_does_not_shorten_task_time(self):
        event = self.event()
        event.observe(0.0)
        self.warn()
        event.observe(3.9)
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertTrue(result.completed)
        self.assertEqual(result.task_time, 4.0)
        self.assertAlmostEqual(result.s_time, 2.0 / 3.0)

    def test_collision_after_safe_gap_cancels_efficiency_completion(self):
        event = self.event()
        self.warn()
        self.vehicle.cars["merge"]["pos"] = (80.0, 0.0)
        for t in (0.0, 1.0, 2.0):
            event.observe(t)
        self.collisions.append(SimpleNamespace(collider="rear", victim="merge"))
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertTrue(result.collision)
        self.assertFalse(result.completed)
        self.assertEqual(result.performance_score, 0.0)
        self.assertEqual(result.efficiency_status, "collision")

    def test_end_speed_and_reference_are_from_window_end(self):
        event = self.event()
        self.warn()
        event.observe(0.0)
        event.observe(1.0)
        self.vehicle.cars["rear"]["speed"] = 18.0
        self.vehicle.cars["merge"]["speed"] = 24.0
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertEqual(result.end_speed, 18.0)
        self.assertEqual(result.completion_speed, 18.0)
        self.assertEqual(result.traffic_avg_speed_end, 24.0)
        self.assertEqual(result.traffic_avg_speed_at_completion, 24.0)
        self.assertAlmostEqual(result.s_speed, 0.4)
        self.assertAlmostEqual(result.performance_score, (2.0 / 3.0 + 0.4) / 2)

    def test_collision_before_observer_creation_still_rejects_efficiency_completion(self):
        event = self.event()
        self.vehicle.cars["rear"]["pos"] = (310.0, 0.0)
        self.vehicle.cars["third"] = car(300.0)
        self.collisions.append(SimpleNamespace(collider="rear", victim="third"))
        event.observe(0.0)
        self.assertNotIn("rear", event.observers)

        self.collisions.clear()
        self.vehicle.cars["rear"]["pos"] = (50.0, 0.0)
        self.warn()
        event.observe(1.0)
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertFalse(result.completed)
        self.assertEqual(result.performance_score, 0.0)
        self.assertEqual(result.efficiency_status, "collision")
        self.assertTrue(result.efficiency_collision_seen)
        # The additional full-window history only changes efficiency, not legacy R/safety.
        self.assertFalse(result.collision)
        self.assertTrue(result.valid)
        self.assertTrue(result.reliability_success)

    def test_no_endpoint_sample_cannot_confirm_collision_free_window(self):
        event = self.event()
        self.warn()
        event.observe(0.0)
        event.observe(1.0)
        result = event.finish(4.0)
        self.assertFalse(result.completed)
        self.assertEqual(result.performance_score, 0.0)
        self.assertIsNone(result.end_speed)
        self.assertEqual(result.efficiency_status, "missing_endpoint_sample")

    def test_missing_traffic_reference_is_recorded_without_fabricating_speed(self):
        event = self.event()
        self.warn()
        event.observe(0.0)
        del self.vehicle.cars["merge"]
        event.observe(4.0)
        result = event.finish(4.0)
        self.assertTrue(result.completed)
        self.assertIsNone(result.traffic_avg_speed_end)
        self.assertEqual(result.s_speed, 0.0)
        self.assertAlmostEqual(result.performance_score, 1.0 / 3.0)
        self.assertEqual(result.efficiency_status, "completed_missing_traffic_reference")

    def test_first_velocity_difference_does_not_create_artificial_jerk(self):
        evaluator = subject.CompositeScoreEvaluator(self.cfg)
        evaluator.start_episode("rear", 0.0)
        for t, speed in [(0.0, 10.0), (1.0, 12.0), (2.0, 14.0)]:
            self.vehicle.cars["rear"]["speed"] = speed
            evaluator.step(t)
        self.assertEqual([s.jerk for s in evaluator.active["samples"]], [0.0, 0.0, 0.0])

    def test_runner_writes_twenty_events_without_starting_a_simulator(self):
        report, rows, selection_count = self.run_fake_experiment(disconnect=False)
        self.assertEqual(report["status"], "target_reached")
        self.assertEqual(report["N"], 20)
        self.assertEqual(report["Ns"], 20)
        self.assertEqual(len(rows), 20)
        self.assertEqual(selection_count, 20)
        self.assertEqual(rows[-1]["effective_event_id"], "20")
        self.assertEqual(rows[-1]["end_speed"], "20.0")
        self.assertEqual(rows[-1]["traffic_avg_speed_end"], "20.0")
        self.assertEqual(rows[-1]["efficiency_status"], "completed_at_window_end")
        self.assertEqual(rows[-1]["efficiency_collision_seen"], "False")
        self.assertEqual(rows[-1]["ego_type_id"], "passenger")
        self.assertEqual(report["traffic_penetration"]["observed_unique_vehicles"], 2)
        self.assertEqual(report["traffic_penetration"]["unknown_vehicles"], 2)
        self.assertIn("penetration_profile", report["metadata"])
        self.assertTrue(report["metadata"]["mainline_background_lane_lock"]["enabled"])
        self.assertEqual(report["metadata"]["efficiency_rule"], "warning_collision_free_fixed_window_v1")

    def test_runner_stops_at_ten_events_for_progress_report(self):
        report, rows, selection_count = self.run_fake_experiment(disconnect=False, event_target=10)
        self.assertEqual(report["N"], 10)
        self.assertEqual(len(rows), 10)
        self.assertEqual(selection_count, 10)
        self.assertEqual(report["efficiency_completed_effective_events"], 10)

    def test_disconnect_preserves_incomplete_attempt_and_status(self):
        report, rows, _ = self.run_fake_experiment(disconnect=True)
        self.assertEqual(report["status"], "connection_lost")
        self.assertEqual(report["N"], 0)
        self.assertEqual(report["attempts"], 1)
        self.assertEqual(len(rows), 1)
        self.assertIn("incomplete_window", rows[0]["notes"])

    def test_default_continuation_keeps_twenty_results_until_external_stop(self):
        report, rows, selection_count = self.run_fake_experiment(disconnect=False, keep_stepping=True)
        self.assertEqual(report["status"], "target_reached")
        self.assertEqual(report["termination_reason"], "traci_step_failed")
        self.assertEqual(report["N"], 20)
        self.assertEqual(len(rows), 20)
        self.assertEqual(selection_count, 20)

    def run_fake_experiment(self, disconnect, keep_stepping=False, event_target=20):
        # mkdtemp 不自动删除文件；保留离线检查文件，不触碰真实实验输出。
        output_root = Path(tempfile.mkdtemp(prefix="scene8-offline-check-"))
        clock = SimpleNamespace(time=0.0)
        self.api.simulation.getTime = lambda: clock.time
        self.api.simulation.getDeltaT = lambda: 1.0
        self.api.getVersion = lambda: (0, "offline-test")

        def no_gui(*args):
            raise subject.traci.TraCIException("no GUI in offline test")

        self.api.gui = SimpleNamespace(trackVehicle=no_gui, setZoom=no_gui)

        def select():
            self.vehicle.cars["rear"]["color"] = (255, 255, 0, 255)
            return "merge"

        testcase = self

        class FakeClient:
            connected = True

            def tick(self):
                testcase.assertEqual(testcase.vehicle.getLaneChangeMode("rear"), 512)
                if disconnect or (keep_stepping and clock.time >= 99.0):
                    self.connected = False
                    return False
                clock.time += 1.0
                testcase.warn()
                return True

            def close(self):
                self.connected = False

        root_logger = logging.getLogger()
        old_handlers = root_logger.handlers[:]
        try:
            with patch.object(subject, "OUTPUT_ROOT", output_root), \
                 patch.object(subject, "EVAL_EVENT_TARGET", event_target), \
                 patch.object(subject, "KEEP_STEPPING_AFTER_TARGET", keep_stepping), \
                 patch.object(subject, "ManualSumoClient", FakeClient), \
                 patch.object(subject, "_recover_collisions"), \
                 patch.object(subject, "_boost_rear"), \
                 patch.object(subject, "_release_merger"), \
                 patch.object(subject, "_select_merger", side_effect=select) as selection, \
                 patch.object(subject.original_scene8, "RedInterveneController",
                              return_value=SimpleNamespace(apply=lambda vid, now:
                                                           self.vehicle.setLaneChangeMode(vid, 1621))), \
                 redirect_stderr(io.StringIO()):
                subject.main()
            folder = next(output_root.iterdir())
            report = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
            with (folder / "episodes.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            return report, rows, selection.call_count
        finally:
            for handler in root_logger.handlers:
                if handler not in old_handlers:
                    handler.close()
            root_logger.handlers = old_handlers


@unittest.skipUnless(AVAILABLE, "new entry has not been implemented")
class TestScene5FormulaParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        reference_path = ROOT / "scene5/sumo_integration/risk_and_eval_composite0920_seed_target.py"
        tree = ast.parse(reference_path.read_text(encoding="utf-8-sig"))
        names = {"CompositeScoreConfig", "VehicleSample", "EpisodeResult", "CompositeScoreEvaluator"}
        selected = ast.Module(body=[n for n in tree.body if isinstance(n, ast.ClassDef) and n.name in names],
                              type_ignores=[])
        cls.reference = dict(subject.__dict__)
        exec(compile(selected, str(reference_path), "exec"), cls.reference)

    def test_safety_efficiency_comfort_match_original_at_boundaries(self):
        cfg = subject.CompositeScoreConfig(csv_path="")
        ours = subject.CompositeScoreEvaluator(cfg)
        ref = self.reference["CompositeScoreEvaluator"](cfg)
        for delta_v in [0.0, 1.0, cfg.delta_v_thr, cfg.delta_v_thr + 0.01]:
            for penetration in [0.0, 0.4, 2.0]:
                ep = dict(collision=True, max_delta_v=delta_v,
                          max_penetration_m=penetration, max_collision_energy_j=12000.0)
                self.assertAlmostEqual(ours._calc_safety(ep), ref._calc_safety(ep))
        for done in [None, 2.0, 3.0, 4.0, 6.0, 8.0]:
            ep = dict(start_time=0.0, completion_time=done,
                      completion_speed=18.0, traffic_avg_speed_at_completion=20.0)
            self.assertEqual(ours._calc_performance(ep), ref._calc_performance(ep))
        for lat, jerk in [(0.0, 0.0), (0.315, 2.0), (1.0, 8.0), (2.0, 15.0), (4.0, 20.0)]:
            sample = subject.VehicleSample(0.0, "rear", (0.0, 0.0), (20.0, 0.0),
                                           20.0, "-10_2", 0.0, accel_lat=lat, jerk=jerk)
            self.assertEqual(ours._calc_comfort([sample]), ref._calc_comfort([sample]))
        self.assertAlmostEqual(ours._weighted_sum(1.0, 0.5, 0.0), 0.575)


if __name__ == "__main__":
    unittest.main()
