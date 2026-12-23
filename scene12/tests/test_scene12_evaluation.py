"""Offline tests; never launch or connect to SUMO/OMNeT++."""
import ast
import csv
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import logging
import io
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
import unittest
import xml.etree.ElementTree as ET
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scene12"))
TOOLS = Path(os.environ.get("SUMO_HOME", ".")) / "tools"
sys.path.insert(0, str(TOOLS))
AVAILABLE = all(importlib.util.find_spec(name) is not None for name in
                ("scene12_experiment", "scene12_scoring", "risk_left_collision_eval_omnet"))
if AVAILABLE:
    import scene12_experiment as experiment
    import scene12_scoring as scoring
    import risk_left_collision_eval_omnet as runtime
SOURCE = Path("inputs/scene12")


class TestEntry(unittest.TestCase):
    def test_separate_tools_exist(self):
        self.assertTrue(AVAILABLE, "scene12 preparation, scoring and evaluation tools are required")

    def test_cli_exposes_default_and_configurable_braking(self):
        for options, expected in (([], 6.0), (["--brake-decel", "8"], 8.0)):
            with patch.object(runtime, "run", return_value=0) as run:
                self.assertEqual(runtime.main(options), 0)
            args = run.call_args[0][0]
            self.assertTrue(hasattr(args, "brake_decel"), "CLI must expose explicit braking")
            self.assertEqual(args.brake_decel, expected)

    def test_invalid_braking_is_rejected_without_entering_run(self):
        for value in ("0", "-2", "nan", "inf"):
            with patch.object(runtime, "run") as run, redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as stopped:
                    runtime.main(["--brake-decel", value])
            self.assertEqual(stopped.exception.code, 2)
            run.assert_not_called()

    def test_cli_help_can_be_printed_on_a_gbk_windows_console(self):
        output = io.TextIOWrapper(io.BytesIO(), encoding="gbk")
        with redirect_stdout(output), self.assertRaises(SystemExit) as stopped:
            runtime.main(["--help"])
        self.assertEqual(stopped.exception.code, 0)


@unittest.skipUnless(AVAILABLE, "implementation missing")
class TestPreparation(unittest.TestCase):
    def make_case(self, count=20, seed=7, cav_percent=None):
        # 保留测试文件，不自动清理。
        folder = Path(tempfile.mkdtemp(prefix="scene12-offline-check-")) / "case"
        return experiment.prepare_case(SOURCE, folder, count, seed, cav_percent=cav_percent)

    def test_twenty_events_and_geometric_arrival_alignment(self):
        case = self.make_case()
        manifest = experiment.load_manifest(case / "scene12_events.json")
        self.assertEqual(len(manifest["events"]), 20)
        self.assertEqual(manifest["end_time"], 610.0)
        for direction in range(4):
            events = [e for e in manifest["events"] if e["direction"] == direction]
            self.assertEqual(len(events), 5)
            self.assertEqual({e["through_lane"].rsplit("_", 1)[1] for e in events}, {"3"})
        for e in manifest["events"]:
            times = []
            for role in ("left", "through"):
                self.assertGreaterEqual(e[role + "_margin"], 5.0)
                times.append(e[role + "_offset"] +
                             (e[role + "_margin"] + e[role + "_conflict_distance"] +
                              e[role + "_length"] / 2) / e[role + "_speed"])
            self.assertAlmostEqual(times[0], times[1], places=7)
        self.assertEqual(len({tuple(e["conflict_point"]) for e in manifest["events"]}), 4)

    def test_braking_paths_cover_all_planned_incoming_and_outgoing_lanes(self):
        manifest = experiment.load_manifest(self.make_case() / "scene12_events.json")
        paths = runtime.load_braking_paths(SOURCE / "road.net.xml", manifest["events"])
        net = ET.parse(SOURCE / "road.net.xml").getroot()
        lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
        self.assertEqual(len(paths), 40)
        for spec in manifest["events"]:
            for role in ("left", "through"):
                path = paths[spec[role + "_id"]]
                expected_start = tuple(map(float, lanes[spec[role + "_lane"]].get("shape").split()[0].split(",")))
                self.assertEqual(path[0], expected_start)
                self.assertGreater(len(path), 4)

    def test_same_seed_reproduces_events_different_seed_changes_parameters(self):
        a = experiment.load_manifest(self.make_case(seed=7) / "scene12_events.json")
        b = experiment.load_manifest(self.make_case(seed=7) / "scene12_events.json")
        c = experiment.load_manifest(self.make_case(seed=8) / "scene12_events.json")
        self.assertEqual(a["events"], b["events"])
        self.assertNotEqual(a["events"], c["events"])

    def test_generated_inputs_keep_filenames_and_40_risk_vehicles(self):
        case = self.make_case()
        routes = ET.parse(case / "sumo.rou1.xml").getroot()
        self.assertEqual(len(routes.findall("vehicle")), 40)
        cfg = ET.parse(case / "simulation.sumo.cfg").getroot()
        self.assertEqual(cfg.find("time/end").get("value"), "610")
        self.assertEqual(cfg.find("traci_server/num-clients").get("value"), "2")
        ini = (case / "scene12.ini").read_text(encoding="utf-8")
        self.assertIn("sim-time-limit = 610s", ini)
        self.assertIn("*.manager.autoShutdown = false", ini)
        self.assertIn('xmldoc("scene12.launchd.xml")', ini)
        self.assertIn('value="carlavtypes.rou.xml,sumo.rou1.xml"',
                      (case / "simulation.sumo.cfg").read_text(encoding="utf-8"))

    def test_all_generated_departures_allow_the_vehicle_class_and_route(self):
        case = self.make_case(cav_percent=20)
        net = ET.parse(SOURCE / "road.net.xml").getroot()
        lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
        routes = ET.parse(case / "sumo.rou1.xml").getroot()
        definitions = {r.get("id"): r.get("edges").split() for r in routes.findall("route")}
        classes = {t.get("id"): t.get("vClass", "passenger")
                   for t in ET.parse(case / "carlavtypes.rou.xml").getroot().findall("vType")}
        count = 0
        for actor in routes:
            if actor.tag not in ("vehicle", "flow"):
                continue
            count += 1
            incoming, outgoing = definitions[actor.get("route")]
            lane_id = incoming + "_" + actor.get("departLane")
            lane, vclass = lanes[lane_id], classes[actor.get("type")]
            with self.subTest(actor=actor.get("id"), lane=lane_id):
                allow = lane.get("allow")
                self.assertTrue(allow is None or vclass in allow.split(),
                                "%s cannot depart on %s (allow=%s)" % (actor.get("id"), lane_id, allow))
                self.assertNotIn(vclass, lane.get("disallow", "").split())
                self.assertTrue(any(c.get("from") == incoming and c.get("to") == outgoing and
                                    c.get("fromLane") == actor.get("departLane")
                                    for c in net.findall("connection")))
        self.assertEqual(count, 100)

    def test_legal_connection_checks_internal_and_exit_lane_permissions(self):
        self.assertTrue(hasattr(experiment, "legal_connection_lanes"), "permission-aware lane selection required")
        net = ET.fromstring('''<net>
          <edge id="in"><lane id="in_0" index="0" allow="passenger"/></edge>
          <edge id=":j"><lane id=":j_0" index="0" allow="bicycle"/></edge>
          <edge id="out"><lane id="out_0" index="0" allow="passenger"/></edge>
          <connection from="in" fromLane="0" to="out" toLane="0" via=":j_0"/>
          <connection from=":j" fromLane="0" to="out" toLane="0"/>
        </net>''')
        self.assertEqual(experiment.legal_connection_lanes(net, "in", "out", "passenger"), [])
        net.find("edge[@id=':j']/lane").set("allow", "passenger")
        self.assertEqual(experiment.legal_connection_lanes(net, "in", "out", "passenger"), ["in_0"])
        net.find("edge[@id='out']/lane").set("allow", "bicycle")
        self.assertEqual(experiment.legal_connection_lanes(net, "in", "out", "passenger"), [])

    def test_apply_rejects_prohibited_departure_even_when_manifest_hash_is_valid(self):
        case = self.make_case(cav_percent=20)
        live = Path(tempfile.mkdtemp(prefix="scene12-offline-invalid-departure-"))
        for name in experiment.LIVE_FILES + experiment.ASSETS + ("scene12_events.json",):
            (live / name).write_bytes((SOURCE / name).read_bytes())
        originals = {p.name: p.read_bytes() for p in live.iterdir()}
        path = case / "sumo.rou1.xml"
        tree = ET.parse(path)
        tree.getroot().find("vehicle[@id='risk_east_through_01']").set("departLane", "1")
        path.write_bytes(ET.tostring(tree.getroot(), encoding="utf-8", xml_declaration=True))
        manifest_path = case / "scene12_events.json"
        manifest = experiment.load_manifest(manifest_path)
        manifest["input_hashes"]["sumo.rou1.xml"] = experiment.sha256(path)
        manifest.pop("manifest_id")
        manifest["manifest_id"] = experiment.digest(manifest)
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "risk_east_through_01"):
            experiment.apply_case(case, live)
        self.assertEqual({p.name: p.read_bytes() for p in live.iterdir()}, originals)

    def test_generation_disables_shutdown_even_if_source_enables_it(self):
        source = Path(tempfile.mkdtemp(prefix="scene12-offline-shutdown-source-"))
        for name in experiment.LIVE_FILES + experiment.ASSETS + ("scene12_events.json",):
            (source / name).write_bytes((SOURCE / name).read_bytes())
        ini = (source / "scene12.ini").read_text(encoding="utf-8-sig")
        ini = ini.replace("*.manager.autoShutdown = false", "*.manager.autoShutdown = true")
        self.assertIn("*.manager.autoShutdown = true", ini)
        (source / "scene12.ini").write_text(ini, encoding="utf-8")
        case = experiment.prepare_case(source, source / "case", 20, 7, cav_percent=20)
        actual = (case / "scene12.ini").read_text(encoding="utf-8")
        self.assertIn("*.manager.autoShutdown = false", actual)
        self.assertNotIn("*.manager.autoShutdown = true", actual)
        manifest = experiment.load_manifest(case / "scene12_events.json")
        self.assertEqual(manifest["input_hashes"]["scene12.ini"], experiment.sha256(case / "scene12.ini"))

    def test_manifest_tampering_is_rejected(self):
        path = self.make_case() / "scene12_events.json"
        payload = json.loads(path.read_text(encoding="utf-8"))
        payload["events"][0]["left_speed"] += 1.0
        path.write_text(json.dumps(payload), encoding="utf-8")
        with self.assertRaises(ValueError):
            experiment.load_manifest(path)

    def test_existing_case_is_never_overwritten(self):
        case = self.make_case()
        with self.assertRaises(FileExistsError):
            experiment.prepare_case(SOURCE, case, 20, 7)

    def test_apply_keeps_backup_and_next_case_keeps_original_background_templates(self):
        case = self.make_case()
        live = Path(tempfile.mkdtemp(prefix="scene12-offline-live-"))
        for name in experiment.LIVE_FILES + experiment.ASSETS:
            (live / name).write_bytes((SOURCE / name).read_bytes())
        originals = {name: experiment.sha256(live / name) for name in experiment.LIVE_FILES}
        backup = experiment.apply_case(case, live)
        self.assertTrue(backup.is_dir())
        for name, value in originals.items():
            self.assertEqual(experiment.sha256(backup / name), value)
        next_case = live.parent / (live.name + "_next")
        experiment.prepare_case(live, next_case, 20, 8)
        flows = ET.parse(next_case / "sumo.rou1.xml").getroot().findall("flow")
        self.assertEqual(len(flows), 60)


@unittest.skipUnless(AVAILABLE, "implementation missing")
class TestScoring(unittest.TestCase):
    def test_formula_parity_with_scene5(self):
        path = ROOT / "scene5/sumo_integration/risk_and_eval_composite0920_seed_target.py"
        tree = ast.parse(path.read_text(encoding="utf-8-sig"))
        names = {"CompositeScoreConfig", "VehicleSample", "EpisodeResult", "CompositeScoreEvaluator"}
        selected = ast.Module(body=[n for n in tree.body if isinstance(n, ast.ClassDef) and n.name in names],
                              type_ignores=[])
        ns = dict(scoring.__dict__)
        exec(compile(selected, str(path), "exec"), ns)
        cfg = scoring.CompositeScoreConfig(csv_path="")
        ours = scoring.ScoreModel(cfg)
        ref = ns["CompositeScoreEvaluator"](cfg)
        for dv in [0.0, 1.0, cfg.delta_v_thr, cfg.delta_v_thr + 1.0]:
            ep = dict(collision=True, max_delta_v=dv, max_penetration_m=0.4, max_collision_energy_j=10000.0)
            self.assertEqual(ours._calc_safety(ep), ref._calc_safety(ep))
        for duration in [None, 2.0, 3.0, 5.0, 7.0]:
            ep = dict(start_time=0.0, completion_time=duration, completion_speed=9.0,
                      traffic_avg_speed_at_completion=10.0)
            self.assertEqual(ours._calc_performance(ep), ref._calc_performance(ep))
        sample = scoring.VehicleSample(0.0, "car", (0.0, 0.0), (10.0, 0.0), 10.0, "lane", 0.0,
                                       accel_lat=1.0, jerk=8.0)
        self.assertEqual(ours._calc_comfort([sample]), ref._calc_comfort([sample]))


@unittest.skipUnless(AVAILABLE, "implementation missing")
class TestOutcomes(unittest.TestCase):
    def test_pair_requires_completion_and_timely_intervention(self):
        self.assertFalse(runtime.classify_outcome(True, False, True, False)["success"])
        self.assertFalse(runtime.classify_outcome(True, True, False, False)["success"])
        self.assertFalse(runtime.classify_outcome(True, True, True, True)["success"])
        self.assertTrue(runtime.classify_outcome(True, True, True, False)["success"])
        self.assertFalse(runtime.classify_outcome(False, True, True, False)["valid"])

    def test_unsuccessful_events_stay_in_denominator_and_freeze_at_twenty(self):
        ledger = runtime.EventLedger(target=20, mode="joint")
        for index in range(20):
            ledger.add(dict(event_id=index + 1, valid=True, success=index % 2 == 0,
                            collision=index % 2 != 0, pair_collision=index % 2 != 0,
                            completed=True, warned=True, total_score=0.7,
                            safety_score=1.0, performance_score=0.5, comfort_score=0.5))
        self.assertEqual(ledger.summary()["N"], 20)
        self.assertEqual(ledger.summary()["Ns"], 10)
        self.assertEqual(ledger.summary()["R"], 0.5)
        self.assertFalse(ledger.add(dict(event_id=21, valid=True)))

    def test_baseline_cannot_claim_pass_without_actual_pair_collision(self):
        ledger = runtime.EventLedger(target=2, mode="baseline")
        for i, collided in enumerate([True, False]):
            ledger.add(dict(event_id=i + 1, valid=True, success=False, collision=collided,
                            pair_collision=collided, completed=False, warned=False,
                            total_score=0.0, safety_score=0.0, performance_score=0.0, comfort_score=0.0))
        summary = ledger.summary()
        self.assertFalse(summary["baseline_accepted"])
        self.assertEqual(summary["baseline_passed_ids"], [1])
        self.assertIsNone(summary["R"])

    def test_configured_mass_controls_collision_estimate(self):
        case = TestPreparation().make_case()
        spec = experiment.load_manifest(case / "scene12_events.json")["events"][0]
        vehicle = runtime.VehicleAssessment(spec, "left")
        vehicle.cfg = replace(vehicle.cfg, ego_mass_kg=1000.0, other_mass_kg=3000.0)
        own = dict(pos=(0.0, 0.0), velocity=(10.0, 0.0), length=4.0, width=2.0)
        other = dict(pos=(2.0, 0.0), velocity=(0.0, 0.0), length=4.0, width=2.0)
        vehicle.mark_collision(own, other, SimpleNamespace(), True)
        self.assertAlmostEqual(vehicle.max_delta_v, 8.25)

    def test_joint_control_never_overwrites_intervened_vehicle(self):
        spec = experiment.load_manifest(TestPreparation().make_case() / "scene12_events.json")["events"][0]
        event = runtime.ConflictEvent(spec, "joint")
        event.stage_time = 10.0
        ids = set(event.vehicles)
        red = SimpleNamespace(sumo_controlled={spec["left_id"]})
        with patch.object(event.helper, "_release_vehicle") as release:
            event.drive(11.0, ids, red)
        self.assertEqual(release.call_count, 1)
        self.assertEqual(release.call_args[0][0], spec["through_id"])

    def test_pre_stage_intervention_is_not_overwritten_by_teleport_or_speed_control(self):
        spec = experiment.load_manifest(TestPreparation().make_case() / "scene12_events.json")["events"][0]
        event = runtime.ConflictEvent(spec, "joint")
        red = SimpleNamespace(sumo_controlled={spec["left_id"]})
        with patch.object(event.helper, "_prepare_vehicle") as prepare, self.assertLogs(level="WARNING"):
            event.drive(10.05, set(event.vehicles), red)
        self.assertEqual(prepare.call_count, 0)

    def test_impact_speeds_and_incoming_normal_survive_post_contact_speed_change(self):
        spec = experiment.load_manifest(TestPreparation().make_case() / "scene12_events.json")["events"][0]
        vehicle = runtime.VehicleAssessment(spec, "left")
        vehicle.latest = dict(pos=(0.0, 0.0), velocity=(10.0, 0.0), heading=(1.0, 0.0), length=4.0, width=2.0)
        own = dict(pos=(2.1, 0.0), velocity=(0.0, 0.0), heading=(1.0, 0.0), length=4.0, width=2.0)
        other = dict(pos=(2.0, 0.0), velocity=(0.0, 0.0), heading=(1.0, 0.0), length=4.0, width=2.0)
        impact = SimpleNamespace(colliderSpeed=10.0, victimSpeed=0.0)
        vehicle.mark_collision(own, other, impact, True)
        self.assertAlmostEqual(vehicle.max_delta_v, 5.5)

    def test_incomplete_baseline_acceptance_has_nonzero_exit(self):
        case = TestPreparation().make_case()
        for name in experiment.ASSETS:
            (case / name).write_bytes((SOURCE / name).read_bytes())
        manifest = experiment.load_manifest(case / "scene12_events.json")
        output = Path(tempfile.mkdtemp(prefix="scene12-offline-results-"))
        report = self.fake_run(case, manifest, output, "baseline", missing_collision=20, expected_exit=3)
        self.assertFalse(report["baseline_accepted"])

    def test_warning_after_safe_completion_cannot_receive_architecture_credit(self):
        spec = experiment.load_manifest(TestPreparation().make_case() / "scene12_events.json")["events"][0]
        event = runtime.ConflictEvent(spec, "joint")
        for vid, assessment in event.vehicles.items():
            assessment.release_time = 10.3
            assessment.completion_time = 17.0
            assessment.completion_speed = 10.0
            for t in (10.35, 10.4, 10.45):
                assessment.model.push(scoring.VehicleSample(t, vid, (0.0, 0.0), (10.0, 0.0), 10.0, "lane", 0.0))
        event.warning_times[spec["left_id"]] = 21.0
        result, _ = event.finish(22.5)
        self.assertTrue(result["valid"])
        self.assertFalse(result["success"])

    def test_paired_fake_runs_cover_twenty_baseline_collisions_and_joint_safe_passages(self):
        case = TestPreparation().make_case()
        for name in experiment.ASSETS:
            (case / name).write_bytes((SOURCE / name).read_bytes())
        manifest = experiment.load_manifest(case / "scene12_events.json")
        output = Path(tempfile.mkdtemp(prefix="scene12-offline-results-"))
        baseline = self.fake_run(case, manifest, output, "baseline")
        self.assertTrue(baseline["baseline_accepted"])
        self.assertEqual(baseline["N"], 20)
        baseline_path = next(output.rglob("baseline_*/summary.json"))
        joint = self.fake_run(case, manifest, output, "joint", baseline_path)
        self.assertEqual(joint["N"], 20)
        self.assertEqual(joint["Ns"], 20)
        self.assertEqual(joint["collisions"], 0)
        self.assertEqual(joint["R"], 1.0)
        self.assertTrue(joint["baseline_verified"])
        self.assertFalse(joint["provisional"])
        self.assertEqual(joint.get("intervention_config", {}).get("policy"), "offline_test_controller")
        self.assertEqual(baseline.get("intervention_config", {}).get("policy"), "baseline_no_red_response")

    def test_penetration_pair_outputs_and_cross_rate_baseline_is_rejected(self):
        case = TestPreparation().make_case(cav_percent=20)
        manifest = experiment.load_manifest(case / "scene12_events.json")
        for name in manifest["asset_hashes"]:
            (case / name).write_bytes((SOURCE / name).read_bytes())
        output = Path(tempfile.mkdtemp(prefix="scene12-offline-penetration-results-"))
        baseline = self.fake_run(case, manifest, output, "baseline")
        self.assertTrue(baseline["baseline_accepted"])
        self.assertEqual(baseline["penetration"]["configured_cav_percent"], 20)
        self.assertEqual(baseline["traffic_penetration"]["cav_vehicles"], 8)
        self.assertEqual(baseline["traffic_penetration"]["hdv_vehicles"], 32)
        self.assertEqual(baseline["runtime_type_validation"]["status"], "matched_observed")
        baseline_path = next(output.rglob("baseline_*/summary.json"))
        joint = self.fake_run(case, manifest, output, "joint", baseline_path)
        self.assertEqual(joint["Ns"], 20)
        self.assertTrue(joint["baseline_verified"])
        with next(output.rglob("joint_*/vehicles.csv")).open(encoding="utf-8-sig", newline="") as stream:
            cars = list(csv.DictReader(stream))
        self.assertEqual(sum(r["driving_class"] == "CAV" for r in cars), 8)
        self.assertTrue(all(r["planned_type_id"] in r["type_id"] for r in cars))
        other = experiment.load_manifest(TestPreparation().make_case(cav_percent=60) / "scene12_events.json")
        with self.assertRaises(ValueError):
            runtime.verify_baseline(baseline_path, other)

    def test_wrong_live_type_aborts_without_accepting_a_baseline(self):
        case = TestPreparation().make_case(cav_percent=20)
        manifest = experiment.load_manifest(case / "scene12_events.json")
        for name in manifest["asset_hashes"]:
            (case / name).write_bytes((SOURCE / name).read_bytes())
        output = Path(tempfile.mkdtemp(prefix="scene12-offline-mismatch-"))
        report = self.fake_run(case, manifest, output, "baseline", expected_exit=4,
                               wrong_type_id=manifest["events"][0]["left_id"])
        self.assertEqual(report["status"], "input_mismatch")
        self.assertFalse(report["baseline_accepted"])
        self.assertEqual(report["runtime_type_validation"]["mismatched_vehicles"], 1)

    def test_type_mismatch_after_target_still_invalidates_baseline(self):
        case = TestPreparation().make_case(cav_percent=20)
        manifest = experiment.load_manifest(case / "scene12_events.json")
        for name in manifest["asset_hashes"]:
            (case / name).write_bytes((SOURCE / name).read_bytes())
        output = Path(tempfile.mkdtemp(prefix="scene12-offline-late-mismatch-"))
        report = self.fake_run(case, manifest, output, "baseline", expected_exit=4,
                               wrong_type_id=manifest["events"][0]["left_id"],
                               wrong_type_after=609.0, stop_after_target=False)
        self.assertTrue(report["target_reached"])
        self.assertEqual(report["N"], 20)
        self.assertEqual(report["status"], "input_mismatch")
        self.assertFalse(report["baseline_accepted"])

    def fake_run(self, case, manifest, output, mode, baseline_path=None, missing_collision=None, expected_exit=0,
                 wrong_type_id=None, wrong_type_after=0.0, stop_after_target=True):
        clock = SimpleNamespace(time=0.0)
        specs = {e[r + "_id"]: (e, r) for e in manifest["events"] for r in ("left", "through")}
        ids = lambda: [vid for vid, (e, _) in specs.items() if clock.time >= e["stage_time"]]
        def collisions():
            if mode == "joint":
                return []
            return [SimpleNamespace(collider=e["left_id"], victim=e["through_id"])
                    for e in manifest["events"] if 3.5 <= clock.time - e["stage_time"] < 4.0
                    and e["event_id"] != missing_collision]
        def type_id(vid):
            e, role = specs[vid]
            planned = e.get(role + "_type_id", "vehicle.audi.a2" if role == "left" else "vehicle.audi.tt")
            if vid == wrong_type_id and clock.time >= wrong_type_after:
                planned = ("HDV" if planned.startswith("CAV") else "CAV") + "_" + role
            return planned + "@" + vid
        api = SimpleNamespace(simulation=SimpleNamespace(getTime=lambda: clock.time, getCollisions=collisions),
                              vehicle=SimpleNamespace(getIDList=ids, getTypeID=type_id))
        def snapshot(vid, now):
            e, role = specs[vid]
            exited = now - e["stage_time"] >= 6.0
            return dict(time=now, veh_id=vid, pos=(float(e["event_id"] * 100 + (0 if role == "left" else 2)), 0.0),
                        velocity=(e[role + "_speed"], 0.0), speed=e[role + "_speed"],
                        lane_id=e[role + "_lane"], lane_pos=20.0 if exited else 0.0,
                        road=e[role + "_outgoing"] if exited else "incoming", length=4.0, width=2.0,
                        type_id=type_id(vid))
        class Client:
            def __init__(self, *args):
                self.connected = True
            def tick(self):
                clock.time += 0.5
                return True
            def close(self):
                self.connected = False
        class Red:
            def __init__(self, *args, **kwargs):
                self.sumo_controlled = set()
                self.counts = dict(brake=0, hold=0, resume=0, cleanup=0)
            def apply(self, now):
                self.sumo_controlled.update(vid for vid, (e, _) in specs.items() if now - e["stage_time"] >= 2.0)
            def _return_to_sumo_control(self, vid, now):
                self.sumo_controlled.add(vid)
            def finish_event(self, event_id, now):
                pass
            def configuration(self):
                return dict(policy="offline_test_controller")
            def drain_actions(self):
                return []
        args = SimpleNamespace(mode=mode, source=case, baseline_report=baseline_path,
                               allow_unverified_baseline=False, output=output, port=12345,
                               client_order=None, host="offline", retries=1, stop_after_target=stop_after_target)
        logger = logging.getLogger()
        handlers = logger.handlers[:]
        try:
            with patch.object(runtime, "traci", api), \
                 patch.object(runtime, "read_vehicle", side_effect=snapshot), \
                 patch.object(runtime.original, "ExternalSumoClient", Client), \
                 patch.object(runtime.original, "RedInterveneController", Red), \
                 patch.object(runtime, "WarningBrakeController", Red, create=True), \
                 patch.object(runtime.original.PairController, "_prepare_vehicle"), \
                 patch.object(runtime.original.PairController, "_release_vehicle"), \
                 redirect_stderr(io.StringIO()):
                self.assertEqual(runtime.run(args), expected_exit)
            reports = sorted(output.rglob(mode + "_*/summary.json"))
            return json.loads(reports[-1].read_text(encoding="utf-8"))
        finally:
            for handler in logger.handlers:
                if handler not in handlers:
                    handler.close()
            logger.handlers = handlers


if __name__ == "__main__":
    unittest.main()
