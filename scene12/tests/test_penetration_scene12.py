"""Offline HDV/CAV tests; no simulation startup or TraCI connections."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scene12"))
import scene12_experiment as experiment

AVAILABLE = importlib.util.find_spec("scene12_penetration") is not None
if AVAILABLE:
    import scene12_penetration as penetration
SOURCE = Path("inputs/scene12")


class TestEntry(unittest.TestCase):
    def test_penetration_module_exists(self):
        self.assertTrue(AVAILABLE, "The approved scene12 penetration implementation is required")


@unittest.skipUnless(AVAILABLE, "implementation not yet present")
class TestPenetration(unittest.TestCase):
    def prepare(self, percent, seed=7, source=SOURCE):
        folder = Path(tempfile.mkdtemp(prefix="scene12-penetration-check-")) / "case"
        experiment.prepare_case(source, folder, 20, seed, cav_percent=percent)
        return folder, experiment.load_manifest(folder / "scene12_events.json")

    def test_all_rates_keep_geometry_demand_and_role_direction_balance(self):
        previous = None
        old = experiment.generate_events(SOURCE, 20, 7)
        sets = []
        for percent, risk_count, background_count in ((20, 8, 12), (60, 24, 36), (100, 40, 60)):
            folder, m = self.prepare(percent)
            profile = m["penetration"]
            self.assertEqual(profile["configured_cav_percent"], percent)
            self.assertEqual(profile["risk_cav_vehicles"], risk_count)
            self.assertEqual(profile["background_cav_vehicles"], background_count)
            for a, b in zip(old, m["events"]):
                self.assertEqual(a, {k: b[k] for k in a})
            for direction in range(4):
                for role in ("left", "through"):
                    selected = [e for e in m["events"] if e["direction"] == direction]
                    self.assertEqual(sum(e[role + "_type_id"].startswith("CAV_") for e in selected),
                                     {20: 1, 60: 3, 100: 5}[percent])
            routes = ET.parse(folder / "sumo.rou1.xml").getroot()
            self.assertEqual(len(routes.findall("vehicle")), 40)
            self.assertEqual(len(routes.findall("flow")), 60)
            # Strip only the assigned type; all scheduling and route fields must match across rates.
            actors = [{k: v for k, v in a.attrib.items() if k != "type"}
                      for a in routes if a.tag in ("vehicle", "flow")]
            if previous is not None:
                self.assertEqual(actors, previous)
            previous = actors
            sets.append({vid for vid, t in m["vehicle_type_assignments"].items() if t.startswith("CAV_")})
        self.assertLessEqual(sets[0], sets[1])
        self.assertLessEqual(sets[1], sets[2])

    def test_shapes_are_preserved_and_driver_profiles_match_scene5(self):
        folder, m = self.prepare(20)
        types = {t.get("id"): t.attrib for t in ET.parse(folder / "carlavtypes.rou.xml").getroot().findall("vType")}
        refs = {t.get("id"): t.attrib for t in ET.parse(ROOT / "scene12/penetration_templates/scene5_car_profiles.rou.xml").getroot()}
        for role, base in (("left", "vehicle.audi.a2"), ("through", "vehicle.audi.tt")):
            for prefix in ("HDV", "CAV"):
                t = types[prefix + "_" + role]
                for key in ("length", "width", "height", "vClass"):
                    self.assertEqual(t[key], types[base][key])
                for key in ("tau", "sigma", "minGap", "accel", "decel", "emergencyDecel", "lcCooperative"):
                    self.assertEqual(t[key], refs[prefix + "_car"][key])
        self.assertIn("carlavtypes.rou.xml", m["input_hashes"])
        self.assertNotIn("carlavtypes.rou.xml", m["asset_hashes"])

    def test_apply_backups_include_types_and_next_rate_does_not_multiply_flows(self):
        case, m = self.prepare(20)
        live = Path(tempfile.mkdtemp(prefix="scene12-penetration-live-"))
        for name in experiment.LIVE_FILES + experiment.ASSETS:
            (live / name).write_bytes((SOURCE / name).read_bytes())
        original_types = (live / "carlavtypes.rou.xml").read_bytes()
        backup = experiment.apply_case(case, live)
        self.assertEqual((backup / "carlavtypes.rou.xml").read_bytes(), original_types)
        for name, value in m["input_hashes"].items():
            self.assertEqual(experiment.sha256(live / name), value)
        next_case, next_manifest = self.prepare(60, source=live)
        self.assertEqual(len(ET.parse(next_case / "sumo.rou1.xml").getroot().findall("flow")), 60)
        self.assertEqual(next_manifest["penetration"]["background_cav_vehicles"], 36)

    def test_monitor_recognizes_individual_types_and_rejects_wrong_live_inputs(self):
        tracker = penetration.TypeMonitor({"a": "CAV_left", "b": "HDV_through"})
        tracker.observe({"a": "CAV_left@a", "b": "HDV_through", "x": "unrecognized"})
        tracker.observe({"a": "CAV_left@a"})
        stats = tracker.summary()
        self.assertEqual(stats["observed_unique_vehicles"], 3)
        self.assertEqual(stats["unknown_vehicles"], 1)
        self.assertEqual(stats["observed_cav_share_among_classified"], 0.5)
        self.assertEqual(tracker.validation()["status"], "matched_observed")
        with self.assertRaises(penetration.RuntimeTypeMismatch):
            tracker.observe({"b": "CAV_through"})
        self.assertEqual(tracker.validation()["status"], "mismatch")
        self.assertEqual(tracker.validation()["mismatched_vehicles"], 1)

    def test_invalid_percentage_rejected(self):
        for value in (0, 50, 101, True):
            with self.assertRaises(ValueError):
                self.prepare(value)
