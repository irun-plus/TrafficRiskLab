# -*- coding: utf-8 -*-
"""Offline scoring checks: these tests never import or connect to a simulator."""
import ast
import importlib.util
import math
from pathlib import Path
import types
from typing import Any, Dict, List, Tuple
import unittest


ROOT = Path(__file__).resolve().parents[2]
MODULE = ROOT / "scene13" / "scene13_scoring.py"


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE.exists(), "scene13 pure scoring module must exist")
        spec = importlib.util.spec_from_file_location("scene13_scoring_test", MODULE)
        self.scoring = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.scoring)

    def event(self):
        return dict(event_id=1, ego_id="ego", risk_id="risk", exit_edge="exit",
                    t_ideal=8.0, t_max=18.0, speed_limit=10.0, window_s=22.0)

    def test_warning_rate_and_delay_are_separate_from_avoidance(self):
        ledger=self.scoring.EventLedger()
        ledger.add(dict(event_id=1,deployed=True,evidence=True,complete_window=True,collision=False,
                        warned=True,intervention_delay=.8))
        ledger.add(dict(event_id=2,deployed=True,evidence=True,complete_window=True,collision=False,
                        warned=False,intervention_delay=None))
        summary=ledger.summary()
        self.assertEqual(summary['R'],1.)
        self.assertEqual(summary['warning_rate'],.5)
        self.assertEqual(summary['intervention_delay_mean_s'],.8)

    def data(self, time, road="approach", lane_pos=0, speed=9, **extra):
        row = dict(time=time, veh_id="ego", pos=(lane_pos, 0.0),
                   velocity=(speed, 0.0), heading=(1.0, 0.0), speed=speed,
                   lane_id=road + "_0", lane_pos=lane_pos, road=road,
                   length=4.5, width=1.8, type_id="HDV_car")
        row.update(extra)
        return row

    def test_formulas_match_scene5_reference_without_importing_simulator(self):
        source = ROOT / "scene5" / "sumo_integration" / "risk_and_eval_composite0920_seed_target.py"
        tree = ast.parse(source.read_text(encoding="utf-8-sig"))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                   and n.name == "CompositeScoreEvaluator")
        names = {"_clip01", "_weighted_sum", "_calc_safety", "_calc_dynamic_q",
                 "_calc_performance", "_calc_comfort", "_update_accel_and_jerk"}
        methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
        namespace = dict(math=math, Dict=Dict, Any=Any, Tuple=Tuple, List=List,
                         VehicleSample=self.scoring.VehicleSample)
        compiled = ast.Module(body=[ast.ClassDef(name="Reference", bases=[], keywords=[],
                                                body=methods, decorator_list=[])], type_ignores=[])
        exec(compile(ast.fix_missing_locations(compiled), str(source), "exec"), namespace)
        reference = namespace["Reference"]()
        model = self.scoring.ScoreModel()
        reference.cfg = model.cfg
        for dv in (0, 1, model.cfg.delta_v_thr, model.cfg.delta_v_thr + 0.1):
            ep = dict(collision=True, max_delta_v=dv, max_penetration_m=0.25,
                      max_collision_energy_j=5000)
            self.assertAlmostEqual(model._calc_safety(ep), reference._calc_safety(ep))
        ep = dict(start_time=0, completion_time=4.5, completion_speed=8,
                  traffic_avg_speed_at_completion=10)
        self.assertEqual(model._calc_performance(ep), reference._calc_performance(ep))
        reference.active = {"samples": []}
        for t, velocity in [(0, (9, 0)), (0.5, (7, 1)), (1, (6, 0)), (2, (8, 0))]:
            a = self.scoring.VehicleSample(t, "ego", (t, 0), velocity,
                                          math.hypot(*velocity), "a_0", t)
            b = self.scoring.VehicleSample(t, "ego", (t, 0), velocity,
                                          math.hypot(*velocity), "a_0", t)
            model.push(a)
            reference._update_accel_and_jerk(b)
            reference.active["samples"].append(b)
            self.assertAlmostEqual(a.accel_lat, b.accel_lat)
            self.assertAlmostEqual(a.jerk, b.jerk)
        self.assertEqual(model._calc_comfort(model.active["samples"]),
                         reference._calc_comfort(reference.active["samples"]))
        self.assertAlmostEqual(model._weighted_sum(0.2, 0.6, 0.8), 0.49)
        self.assertEqual((model.cfg.a_lat_ideal, model.cfg.a_lat_max,
                          model.cfg.jerk_ideal, model.cfg.jerk_max), (0.315, 2, 2, 15))

    def test_validity_does_not_require_warning_or_motion_or_completion(self):
        result = self.scoring.classify_outcome(True, True, False)
        self.assertTrue(result["valid"])
        self.assertTrue(result["success"])
        self.assertFalse(self.scoring.classify_outcome(False, True, False)["valid"])
        self.assertFalse(self.scoring.classify_outcome(True, True, False, evidence=False)["valid"])

    def test_deployed_failures_stay_valid_and_incomplete_cannot_succeed(self):
        for flags in (dict(lost=True), dict(teleported=True), dict(collision=True),
                      dict(complete_window=False)):
            args = dict(deployed=True, complete_window=True, collision=False)
            args.update(flags)
            result = self.scoring.classify_outcome(**args)
            self.assertTrue(result["valid"])
            self.assertFalse(result["success"])
            self.assertTrue(result["reason"])

    def test_ledger_includes_failure_scores_and_preserves_missing_values(self):
        ledger = self.scoring.EventLedger()
        for eid, extra in [(1, dict(total_score=0.8)),
                           (2, dict(lost=True, total_score=0.2)), (3, {})]:
            row = dict(event_id=eid, deployed=True, evidence=True, complete_window=True,
                       collision=False, completed=False, warned=False)
            row.update(extra)
            ledger.add(row)
        summary = ledger.summary()
        self.assertEqual((summary["N"], summary["Ns"]), (3, 2))
        self.assertAlmostEqual(summary["R"], 2 / 3)
        self.assertAlmostEqual(summary["S"], 0.5)
        self.assertEqual(summary["score_sample_counts"]["total_score"], 2)
        self.assertIsNone(summary["S_comfort"])
        self.assertEqual(summary["N_scored"], 0)
        self.assertEqual(summary["completion_rate"], 0)
        self.assertFalse(summary["complete"])
        with self.assertRaises(ValueError):
            ledger.add(dict(event_id=1))

    def test_twenty_valid_events_without_twenty_windows_is_partial(self):
        ledger = self.scoring.EventLedger()
        for eid in range(20):
            ledger.add(dict(event_id=eid, deployed=True, evidence=True,
                            complete_window=eid < 19, collision=False,
                            safety_score=1, performance_score=0, comfort_score=1,
                            total_score=0.65))
        self.assertTrue(ledger.summary()["target_reached"])
        self.assertFalse(ledger.summary()["complete"])
        complete = self.scoring.EventLedger()
        for eid in range(20):
            complete.add(dict(event_id=eid, deployed=True, evidence=True,
                              complete_window=True, collision=False,
                              safety_score=1, performance_score=0, comfort_score=1,
                              total_score=0.65))
        self.assertTrue(complete.summary()["complete"])

    def test_baseline_accepts_complete_physical_ttc_evidence_without_collision(self):
        ledger = self.scoring.EventLedger(target=1, mode="baseline")
        ledger.add(dict(event_id=1, deployed=True, evidence=True,
                        complete_window=True, collision=False, pair_collision=False))
        result = ledger.summary()
        self.assertTrue(result["baseline_accepted"])
        self.assertEqual(result["baseline_passed_ids"], [1])
        self.assertEqual(result["baseline_collision_ids"], [])
        self.assertFalse(result["complete"], "one event is not a formal twenty-event report")

    def test_observed_traffic_reference_is_kept_separate_from_limit_fallback(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        for t in (0, 1, 2, 3):
            assessment.observe(self.data(t, road="exit", lane_pos=10 + 9 * t,
                                         traffic_avg_speed=8))
        result = assessment.result(22)
        self.assertTrue(result["completed"])
        self.assertEqual(result["reference_speed_source"], "observed_traffic")
        self.assertEqual(result["reference_speed"], 8)
        self.assertEqual(result["traffic_observed_samples"], 4)
        self.assertEqual(result["speed_limit_fallback_samples"], 0)

    def test_samples_with_nonfinite_kinematics_cannot_create_full_scores(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        with self.assertRaises(ValueError):
            assessment.observe(self.data(0, velocity=(float("nan"), 0)))

    def test_no_samples_or_two_samples_do_not_claim_full_comfort(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        for field in ("safety_score", "comfort_score", "total_score"):
            self.assertIsNone(assessment.result(22)[field])
        assessment.observe(self.data(0))
        assessment.observe(self.data(0.5))
        self.assertIsNone(assessment.result(22)["comfort_score"])
        self.assertIsNone(assessment.result(22)["total_score"])

    def test_stopping_does_not_complete_and_time_is_fixed_at_injection(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(10)
        for t in (10, 11, 12):
            assessment.observe(self.data(t, speed=0))
        result = assessment.result(32)
        self.assertFalse(result["completed"])
        self.assertEqual(result["performance_score"], 0)
        self.assertEqual(result["task_time"], 22)
        self.assertEqual((result["t_ideal"], result["t_max"]), (8, 18))
        with self.assertRaises(ValueError):
            assessment.start(11)

    def test_exit_completion_and_limit_fallback_are_explicit(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        for t in (0, 1, 2):
            assessment.observe(self.data(t))
        assessment.observe(self.data(3, road="exit", lane_pos=5.5))
        self.assertFalse(assessment.result(3)["completed"])
        assessment.observe(self.data(4, road="exit", lane_pos=6))
        assessment.observe(self.data(5, road="exit", lane_pos=15))
        result = assessment.result(22)
        self.assertTrue(result["completed"])
        self.assertEqual(result["completion_time"], 5)
        self.assertEqual(result["task_time"], 5)
        self.assertEqual(result["reference_speed_source"], "speed_limit_fallback")
        self.assertEqual(result["traffic_observed_samples"], 0)
        self.assertEqual(result["reference_speed"], 10)
        self.assertAlmostEqual(result["performance_score"], 0.95)

    def test_collision_is_event_safety_and_does_not_change_ego_kinematics(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        for t in (0, 1, 2):
            assessment.observe(self.data(t))
        own = self.data(3, veh_id="risk", lane_pos=8, speed=0)
        other = self.data(3, veh_id="background", lane_pos=9, speed=0)
        collision = types.SimpleNamespace(colliderSpeed=20, victimSpeed=0)
        assessment.mark_collision(own, other, collision, True)
        result = assessment.result(22)
        self.assertTrue(result["collision"])
        self.assertEqual(result["safety_score"], 0)
        self.assertEqual(result["ego_id"], "ego")
        self.assertEqual(result["samples"], 3)
        self.assertEqual(result["comfort_score"], 1)
        self.assertTrue(result["collision_metrics_estimated"])
        self.assertGreater(result["max_delta_v"], 15.65 / 3.6)

    def test_missing_collision_geometry_is_unscored_not_minor_zero_impact(self):
        assessment = self.scoring.VehicleAssessment(self.event())
        assessment.start(0)
        for t in (0, 1, 2):
            assessment.observe(self.data(t))
        assessment.mark_collision(None, None, types.SimpleNamespace(), True)
        result = assessment.result(22)
        self.assertTrue(result["collision"])
        self.assertIsNone(result["safety_score"])
        self.assertIsNone(result["total_score"])


if __name__ == "__main__":
    unittest.main()
