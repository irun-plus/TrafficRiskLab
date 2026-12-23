"""Offline input contracts; never launches SUMO or imports TraCI."""
import copy
import csv
import contextlib
import io
import json
from pathlib import Path
import tempfile
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scene13_experiment as experiment
from scene13_penetration import RuntimeTypeMismatch, TypeMonitor


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        # Retain test artifacts; the user requires confirmation before deletion.
        self.root = Path(tempfile.mkdtemp(prefix="scene13-offline-test-"))
        self.source = self.root / "source"
        self.source.mkdir()
        reference = Path(__file__).resolve().parents[1] / "narrow_bridge"
        for name in ("road.net.xml", "simulation.sumo.cfg", "scene13.ini"):
            (self.source / name).write_bytes((reference / name).read_bytes())
        (self.source / "scene13.launchd.xml").write_text('<launch><copy file="road.net.xml"/><copy file="carlavtypes.rou.xml"/><copy file="myroutes.rou.xml"/><copy file="simulation.sumo.cfg" type="config"/></launch>', encoding="utf-8")
        (self.source / "carlavtypes.rou.xml").write_text('<routes><vType id="original" length="5" width="2"/></routes>', encoding="utf-8")
        (self.source / "myroutes.rou.xml").write_text('<routes><vType id="bridge_car" length="4.5" width="1.8"/></routes>', encoding="utf-8")
        (self.source / "antenna.xml").write_text('<root/>', encoding="utf-8")

    def prepare(self, percent=20, suffix=""):
        return experiment.prepare_case(self.source, self.root / ("case%d%s" % (percent, suffix)), 20, 7, percent)

    def test_same_geometry_exact_quotas_nested_cav_assignments(self):
        manifests = [experiment.load_manifest(self.prepare(p)) for p in (20, 60, 100)]
        selections = []
        geometry = []
        for m, p in zip(manifests, (20, 60, 100)):
            self.assertEqual(len(m["vehicle_type_assignments"]), 400)
            selected = {v for v, t in m["vehicle_type_assignments"].items() if t == "CAV_car"}
            self.assertEqual(len(selected), p * 4)
            selections.append(selected)
            events = copy.deepcopy(m["events"])
            for e in events:
                for role in ("ego", "risk"):
                    e.pop(role + "_type_id")
            geometry.append(events)
            for direction in ("eastbound", "westbound"):
                for role in ("ego", "risk"):
                    ids = [e[role + "_id"] for e in m["events"] if e["direction"] == direction]
                    self.assertEqual(sum(v in selected for v in ids), p // 10)
        self.assertEqual(geometry[0], geometry[1])
        self.assertEqual(geometry[1], geometry[2])
        self.assertTrue(selections[0] <= selections[1] <= selections[2])

    def test_schedule_types_network_and_time_contract(self):
        case = self.prepare()
        m = experiment.load_manifest(case)
        routes = ET.parse(case / "myroutes.rou.xml").getroot()
        actors = routes.findall("vehicle")
        self.assertEqual(len(actors), 400)
        self.assertEqual(len(routes.findall("flow")), 0)
        self.assertEqual(len(routes.findall("vType")), 0)
        self.assertEqual([float(v.get("depart")) for v in actors], sorted(float(v.get("depart")) for v in actors))
        self.assertEqual(experiment.validate_case_inputs(case), 400)
        types = ET.parse(case / "carlavtypes.rou.xml").getroot()
        self.assertIsNotNone(types.find("vType[@id='original']"))
        for name in ("HDV_car", "CAV_car"):
            node = types.find("vType[@id='%s']" % name)
            self.assertEqual((float(node.get("length")), float(node.get("width"))), (4.5, 1.8))
        for i, e in enumerate(m["events"]):
            self.assertEqual(e["start_time"], 20 + 25 * i)
            self.assertEqual(e["deployment_deadline"], e["start_time"] + 5)
            self.assertAlmostEqual(e["risk_depart_pos"] - e["ego_depart_pos"], 4.5 + e["gap_m"])
            self.assertAlmostEqual(e["t_ideal"], e["remaining_distance_m"] / 10 + 1)
            self.assertAlmostEqual(e["t_max"], e["t_ideal"] + 10)
            for role in ('ego','risk'):
                actor=next(v for v in actors if v.get('id')==e[role+'_id'])
                self.assertEqual(actor.get('speedFactor'),'1')
            bg = [v for v in actors if v.get("id").startswith("s13_bg_%02d_" % e["event_id"])]
            self.assertEqual(len(bg), 18)
            for lane in ("0", "1"):
                self.assertEqual(sum(v.get("departLane") == lane for v in bg), 9)
            self.assertTrue(all(e["start_time"] + 8 <= float(v.get("depart")) <= e["start_time"] + 20 for v in bg))
        cfg = ET.parse(case / "simulation.sumo.cfg").getroot()
        for path, value in (("time/end", "600"), ("time/step-length", "0.01"), ("traci_server/remote-port", "9999"), ("traci_server/num-clients", "2")):
            self.assertEqual(cfg.find(path).get("value"), value)
        ini = (case / "scene13.ini").read_text(encoding="utf-8")
        self.assertIn("*.manager.autoShutdown = false", ini)
        self.assertIn("*.manager.seed = 7", ini)
        self.assertIn("accidentCount = 0", ini)
        self.assertEqual((case / "scene13.launchd.xml").read_bytes(), (self.source / "scene13.launchd.xml").read_bytes())

    def test_stable_identity_and_tamper_rejection(self):
        case = self.prepare()
        self.assertEqual(experiment.load_manifest(case)["case_id"], experiment.load_manifest(self.prepare(suffix="repeat"))["case_id"])
        with (case / "myroutes.rou.xml").open("a", encoding="utf-8") as stream:
            stream.write("\n")
        with self.assertRaises(ValueError):
            experiment.load_manifest(case)
        case2 = self.prepare(60)
        mpath = case2 / "scene13_events.json"
        data = json.loads(mpath.read_text(encoding="utf-8"))
        data["events"][0]["gap_m"] += 1
        mpath.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaises(ValueError):
            experiment.load_manifest(case2)

    def test_diagnostic_ini_revision_has_distinct_reproducible_identity(self):
        case=self.prepare();original=experiment.load_manifest(case)
        path=case/'scene13.ini';before=path.read_bytes()
        self.assertEqual(experiment.load_manifest(case,allow_ini_revision=True),original)
        path.write_bytes(before+b'\n# first layout adjustment\n')
        with self.assertRaises(ValueError):experiment.load_manifest(case)
        revised=experiment.load_manifest(case,allow_ini_revision=True)
        self.assertEqual(revised['input_hashes']['scene13.ini'],experiment.sha256(path))
        self.assertEqual(revised['ini_revision']['recorded_case_id'],original['case_id'])
        self.assertNotEqual(revised['case_id'],original['case_id'])
        payload=dict(revised);payload.pop('case_id')
        self.assertEqual(revised['case_id'],experiment.digest(payload))
        self.assertEqual(revised,experiment.load_manifest(case,allow_ini_revision=True))
        path.write_bytes(before+b'\n# second layout adjustment\n')
        self.assertNotEqual(experiment.load_manifest(case,allow_ini_revision=True)['case_id'],revised['case_id'])
        self.assertEqual(json.loads((case/'scene13_events.json').read_text(encoding='utf-8')),original)

    def test_diagnostic_ini_revision_does_not_allow_other_input_or_asset_changes(self):
        case=self.prepare()
        for name in experiment.LIVE_FILES+experiment.ASSETS:
            if name=='scene13.ini':continue
            with self.subTest(file=name):
                path=case/name;before=path.read_bytes()
                path.write_bytes(before+b'\n')
                with self.assertRaisesRegex(ValueError,'hash mismatch'):
                    experiment.load_manifest(case,allow_ini_revision=True)
                path.write_bytes(before)

    def test_diagnostic_ini_revision_does_not_accept_modified_manifest_identity(self):
        case=self.prepare();path=case/'scene13_events.json'
        data=json.loads(path.read_text(encoding='utf-8'));data['cav_percent']=100
        path.write_text(json.dumps(data),encoding='utf-8')
        with self.assertRaisesRegex(ValueError,'identity'):
            experiment.load_manifest(case,allow_ini_revision=True)

    def test_apply_backs_up_all_original_inputs_and_verifies_disk_only(self):
        case = self.prepare()
        (self.source / "scene13_events.json").write_text('{"old_manifest": true}', encoding="utf-8")
        old = {p.name: p.read_bytes() for p in self.source.iterdir() if p.is_file()}
        backup = experiment.apply_case(case, self.source)
        for name, content in old.items():
            self.assertEqual((backup / name).read_bytes(), content)
        self.assertTrue((backup / "backup_inventory.json").is_file())
        check = experiment.verify_live(case, self.source)
        self.assertEqual(check["status"], "matched_disk_inputs")
        self.assertFalse(check["running_parameters_verified"])
        (self.source / "scene13.launchd.xml").write_text("<launch/>", encoding="utf-8")
        with self.assertRaises(ValueError):
            experiment.apply_case(case, self.source)
        with self.assertRaises(ValueError):
            experiment.verify_live(case, self.source)

    def test_asset_tamper_is_rejected_before_any_live_write(self):
        case = self.prepare()
        (case / "road.net.xml").write_bytes((case / "road.net.xml").read_bytes() + b"\n")
        before = {p.name: p.read_bytes() for p in self.source.iterdir() if p.is_file()}
        with self.assertRaises(ValueError):
            experiment.load_manifest(case)
        with self.assertRaises(ValueError):
            experiment.apply_case(case, self.source)
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.source.iterdir() if p.is_file()})
        self.assertFalse(any(p.is_dir() for p in self.source.iterdir()))

    def test_default_prepare_cli_creates_three_single_seed_cases(self):
        output = self.root / "cli_cases"
        with contextlib.redirect_stdout(io.StringIO()):
            experiment.main(["prepare", "--source", str(self.source), "--output", str(output)])
        for percent in (20, 60, 100):
            manifest = experiment.load_manifest(output / ("cav_%03d" % percent))
            self.assertEqual(manifest["seed"], 7)
            self.assertEqual(manifest["target_events"], 20)
            self.assertEqual(manifest["cav_percent"], percent)

    def test_invalid_event_count_cannot_overrun_observation_horizon(self):
        for count in (0, 24, True):
            with self.assertRaises(ValueError):
                experiment.prepare_case(self.source, self.root / ("invalid_%s" % count), count)

    def test_fault_pulse_leaves_time_for_the_nominal_risk_to_develop(self):
        manifest=experiment.load_manifest(self.prepare())
        for event in manifest['events']:
            self.assertGreaterEqual(event['gap_m'],12.5)
            nominal_ttc=event['gap_m']/(event['ego_speed']-event['risk_speed'])
            self.assertGreaterEqual(event['risk_hold_s'],nominal_ttc+0.9)

    def test_type_monitor_handles_derived_types_and_mismatches(self):
        monitor = TypeMonitor({"a": "CAV_car", "b": "HDV_car"})
        monitor.observe({"a": "CAV_car@a", "b": "HDV_car", "c": "unclassified"})
        monitor.observe({"a": "CAV_car@a"})
        self.assertEqual(monitor.summary()["observed_unique_vehicles"], 3)
        self.assertEqual(monitor.validation()["matched_expected_vehicles"], 2)
        with self.assertRaises(RuntimeTypeMismatch):
            monitor.observe({"a": "HDV_car@a"})
        self.assertEqual(monitor.validation()["status"], "mismatch")

    def test_aggregate_preserves_incomplete_and_failed_reports(self):
        folder = self.root / "reports"
        folder.mkdir()
        report = dict(case_id="c", mode="joint", N=20, Ns=18, R=0.9, S=42, target_reached=False,
                      run_status='completed',provisional=True,complete=False,formal_complete=False,
                      penetration={"configured_cav_percent": 20})
        (folder / "summary.json").write_text(json.dumps(report), encoding="utf-8")
        output = self.root / "aggregate.csv"
        self.assertEqual(experiment.aggregate_results(folder, output), 1)
        with output.open(encoding="utf-8-sig", newline="") as stream:
            row = next(csv.DictReader(stream))
        self.assertEqual(row["target_reached"], "False")
        self.assertEqual(row["Ns"], "18")
        self.assertEqual(row['provisional'],'True')
        self.assertEqual(row['run_status'],'completed')


if __name__ == "__main__":
    unittest.main()
