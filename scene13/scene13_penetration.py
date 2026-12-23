"""Scene13 frozen driver profiles, nested type allocation and runtime checks."""
import copy
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

REFERENCE = Path(__file__).resolve().parent / "penetration_templates/scene5_car_profiles.rou.xml"
KNOWN_TYPES = {"HDV_car": "HDV", "CAV_car": "CAV"}


def root_type(type_id):
    return type_id.split("@", 1)[0] if isinstance(type_id, str) else None


def driving_class(type_id):
    return KNOWN_TYPES.get(root_type(type_id), "unknown")


def _select_cav(groups, percent, seed):
    """Fixed per-stratum ranks; increasing percentage only extends prefixes."""
    selected = set()
    for key, values in sorted(groups.items()):
        ranked = sorted(values, key=lambda vid: (hashlib.sha256(
            ("scene13-types:%s:%s:%s" % (seed, key, vid)).encode("utf-8")).hexdigest(), vid))
        selected.update(ranked[:int(len(ranked) * percent / 100.0 + 0.5)])
    return selected


def add_penetration(events, routes, original_types, percent, seed):
    if isinstance(percent, bool) or percent not in (20, 60, 100):
        raise ValueError("CAV percentage must be 20, 60 or 100")
    types = copy.deepcopy(original_types)
    for node in list(types.findall("vType")):
        if node.get("id") in KNOWN_TYPES:
            types.remove(node)
    for reference in ET.parse(str(REFERENCE)).getroot().findall("vType"):
        node = copy.deepcopy(reference)
        node.set("length", "4.5")
        node.set("width", "1.8")
        types.append(node)
    groups = {}
    roles = {}
    for event in events:
        for role in ("ego", "risk"):
            vid = event[role + "_id"]
            groups.setdefault((event["direction"], role), []).append(vid)
            roles[vid] = role
    for vehicle in routes.findall("vehicle"):
        vid = vehicle.get("id")
        if vid not in roles:
            direction = vehicle.get("route").replace("bridge_", "")
            groups.setdefault((direction, "background"), []).append(vid)
    selected = _select_cav(groups, percent, seed)
    assignments = {}
    for vehicle in routes.findall("vehicle"):
        vid = vehicle.get("id")
        assignments[vid] = "CAV_car" if vid in selected else "HDV_car"
        vehicle.set("type", assignments[vid])
    for event in events:
        for role in ("ego", "risk"):
            event[role + "_type_id"] = assignments[event[role + "_id"]]
    risk_ids = set(roles)
    risk_cav = len(risk_ids & selected)
    profile = dict(configured_cav_percent=percent, type_assignment_seed=seed,
                   definition="Frozen scene5 HDV/CAV driving parameters; all types retain existing communication/intervention",
                   scheduled_vehicles=len(assignments), cav_vehicles=len(selected),
                   scheduled_risk_vehicles=len(risk_ids), risk_cav_vehicles=risk_cav,
                   scheduled_background_vehicles=len(assignments) - len(risk_ids),
                   background_cav_vehicles=len(selected) - risk_cav,
                   geometry_rng_unchanged=True, nested_fixed_rank_selection=True,
                   frozen_profile_sha256=hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),
                   risk_vehicle_speed_factor=1.0,background_speed_factor="inherited from HDV/CAV profiles",
                   injection_note="Risk vehicles have fixed speedFactor=1 for feasible common departure speeds; finite fault deployment and common intervention override some driver parameters")
    return ET.tostring(types, encoding="utf-8", xml_declaration=True), profile, assignments


class RuntimeTypeMismatch(ValueError):
    pass


class TypeMonitor:
    """Deduplicate live observations without claiming to verify live parameters."""
    def __init__(self, expected=None):
        self.expected = dict(expected or {})
        self.types = {}
        self.matched = set()
        self.mismatches = {}

    def observe(self, types):
        for vid, type_id in types.items():
            self.types[vid] = type_id
            if vid in self.expected:
                expected = self.expected[vid]
                if root_type(type_id) != expected:
                    self.mismatches[vid] = dict(vehicle_id=vid, expected_type=expected, actual_type=type_id)
                    raise RuntimeTypeMismatch("Live vehicle %s type=%s, expected=%s; restart with the applied case" %
                                              (vid, type_id, expected))
                self.matched.add(vid)

    def summary(self):
        classes = [driving_class(t) for t in self.types.values()]
        cav, hdv = classes.count("CAV"), classes.count("HDV")
        total, known = len(classes), cav + hdv
        return dict(counting_scope="Unique vehicles observed since Python attachment, including those already present",
                    observed_unique_vehicles=total, cav_vehicles=cav, hdv_vehicles=hdv,
                    unknown_vehicles=total - known, classification_coverage=known / total if total else None,
                    observed_cav_share_among_classified=cav / known if known else None)

    def validation(self):
        return dict(status="mismatch" if self.mismatches else "matched_observed" if self.matched else "not_checked",
                    expected_vehicles=len(self.expected), matched_expected_vehicles=len(self.matched),
                    mismatched_vehicles=len(self.mismatches), mismatches=list(self.mismatches.values()),
                    scope="Observed base type IDs against assignments; no running configuration/parameter hash verification")
