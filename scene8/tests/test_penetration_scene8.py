"""Offline XML/configuration checks; never start or connect to SUMO."""
import copy
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

INTEGRATION = Path(__file__).resolve().parents[1] / "sumo_integration"
sys.path.insert(0, str(INTEGRATION))
AVAILABLE = importlib.util.find_spec("scene8_penetration") is not None
if AVAILABLE:
    import scene8_penetration as subject


class TestEntry(unittest.TestCase):
    def test_penetration_tool_exists(self):
        self.assertTrue(AVAILABLE, "The approved penetration configuration tool is required")


@unittest.skipUnless(AVAILABLE, "configuration tool not implemented")
class TestPenetration(unittest.TestCase):
    def test_all_profiles_preserve_each_original_flow_demand_and_route(self):
        baseline = ET.parse(str(INTEGRATION / "penetration_templates/base_flows.rou.xml")).getroot()
        for percent in (20, 60, 100):
            files = subject.build_profile(percent)
            root = ET.fromstring(files["sumo.rou1.xml"])
            types = {v.get("id") for v in ET.fromstring(files["carlavtypes.rou.xml"]).findall("vType")}
            flows = root.findall("flow")
            self.assertEqual([r.attrib for r in root.findall("route")],
                             [r.attrib for r in baseline.findall("route")])
            self.assertAlmostEqual(sum(float(f.get("vehsPerHour")) for f in flows), 4100.0)
            for original in baseline.findall("flow"):
                split = [f for f in flows if f.get("id").startswith(original.get("id") + "_")]
                demand = float(original.get("vehsPerHour"))
                self.assertAlmostEqual(sum(float(f.get("vehsPerHour")) for f in split), demand)
                self.assertAlmostEqual(sum(float(f.get("vehsPerHour")) for f in split
                                           if f.get("type").startswith("CAV_")), demand * percent / 100)
                for f in split:
                    self.assertIn(f.get("type"), types)
                    for key in ("begin", "end", "route", "departLane"):
                        self.assertEqual(f.get(key), original.get(key))

    def test_driver_parameters_match_scene5_and_ramp_dimensions_are_preserved(self):
        files = subject.build_profile(100)
        types = {t.get("id"): t.attrib for t in ET.fromstring(files["carlavtypes.rou.xml"]).findall("vType")}
        reference = ET.parse(str(INTEGRATION / "penetration_templates/scene5_reference_types.rou.xml")).getroot()
        for t in reference.findall("vType"):
            self.assertEqual(types[t.get("id")], t.attrib)
        for prefix in ("HDV", "CAV"):
            ramp, passenger = types[prefix + "_ramp"], types[prefix + "_car"]
            original = types["vehicle.audi.tt"]
            for key in ("length", "width", "height", "vClass"):
                self.assertEqual(ramp[key], original[key])
            for key in ("tau", "sigma", "minGap", "accel", "decel", "emergencyDecel", "lcCooperative"):
                self.assertEqual(ramp[key], passenger[key])

    def test_switch_preserves_backups_and_detects_manual_input_changes(self):
        folder = Path(tempfile.mkdtemp(prefix="scene8-profile-test-"))
        before = {}
        for target, source in [("carlavtypes.rou.xml", "base_types.rou.xml"), ("sumo.rou1.xml", "base_flows.rou.xml")]:
            data = (INTEGRATION / "penetration_templates" / source).read_bytes()
            (folder / target).write_bytes(data)
            before[target] = data
        (folder / "scene8.ini").write_text("unchanged", encoding="utf-8")
        backup = subject.apply_profile(folder, 100)
        for name, data in before.items():
            self.assertEqual((backup / name).read_bytes(), data)
        profile = subject.load_profile(folder)
        self.assertEqual(profile["status"], "verified_files")
        self.assertEqual(profile["configured_cav_percent"], 100)
        backup2 = subject.apply_profile(folder, 20)
        self.assertNotEqual(backup, backup2)
        self.assertEqual(subject.load_profile(folder)["configured_cav_percent"], 20)
        self.assertEqual((folder / "scene8.ini").read_text(), "unchanged")
        with (folder / "sumo.rou1.xml").open("ab") as f:
            f.write(b"\n<!-- manual change -->\n")
        self.assertEqual(subject.load_profile(folder)["status"], "file_hash_mismatch")
        self.assertIsNone(subject.load_profile(folder)["configured_cav_percent"])

    def test_invalid_or_missing_profile_does_not_invent_a_penetration_rate(self):
        for p in (0, 50, 101, 20.5, True):
            with self.assertRaises(ValueError):
                subject.build_profile(p)
        folder = Path(tempfile.mkdtemp(prefix="scene8-profile-missing-"))
        profile = subject.load_profile(folder)
        self.assertEqual(profile["status"], "missing_profile")
        self.assertIsNone(profile["configured_cav_percent"])

    def test_observed_traffic_is_deduplicated_and_unknown_types_are_explicit(self):
        tracker = subject.PenetrationTracker()
        tracker.observe({"a": "CAV_car", "b": "HDV_truck", "c": "vehicle.audi.a2"})
        tracker.observe({"a": "CAV_car", "d": "CAV_ramp"})
        stats = tracker.summary()
        self.assertEqual(stats["observed_unique_vehicles"], 4)
        self.assertEqual(stats["cav_vehicles"], 2)
        self.assertEqual(stats["hdv_vehicles"], 1)
        self.assertEqual(stats["unknown_vehicles"], 1)
        self.assertAlmostEqual(stats["observed_cav_share_among_classified"], 2 / 3)
        self.assertAlmostEqual(stats["classification_coverage"], 3 / 4)
        self.assertIsNone(subject.PenetrationTracker().summary()["observed_cav_share_among_classified"])

    def test_sumo_individual_type_suffix_retains_the_known_driving_class(self):
        tracker = subject.PenetrationTracker()
        tracker.observe({"a": "CAV_car@routeFlow_2_CAV.0", "b": "HDV_ramp@routeFlow_1_HDV.0",
                         "c": "CAV_custom@vehicle.0"})
        stats = tracker.summary()
        self.assertEqual(stats["cav_vehicles"], 1)
        self.assertEqual(stats["hdv_vehicles"], 1)
        self.assertEqual(stats["unknown_vehicles"], 1)
        self.assertEqual(subject.driving_class(None), "unknown")
