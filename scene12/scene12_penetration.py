"""Scene12 driving-behaviour mixtures and read-only runtime type checks."""
import copy
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

KNOWN_TYPES = {prefix + "_" + role: prefix for prefix in ("HDV", "CAV")
               for role in ("left", "through")}
REFERENCE = Path(__file__).resolve().parent / "penetration_templates/scene5_car_profiles.rou.xml"


def root_type(type_id):
    return type_id.split("@", 1)[0] if isinstance(type_id, str) else None


def driving_class(type_id):
    return KNOWN_TYPES.get(root_type(type_id), "unknown")


def _select_cav(groups, percent, seed):
    """Stratified quotas with a separate RNG, independent of geometry generation."""
    rng = random.Random(seed)
    groups = sorted(groups.items())
    quotas = {k: len(v) * percent / 100 for k, v in groups}
    seats = {k: int(math.floor(q)) for k, q in quotas.items()}
    target = int(math.floor(sum(len(v) for _, v in groups) * percent / 100 + 0.5))
    remainder = sorted(quotas, key=lambda k: (-(quotas[k] - seats[k]), k))
    for k in remainder[:target - sum(seats.values())]:
        seats[k] += 1
    selected = set()
    for k, values in groups:
        values = sorted(values)
        rng.shuffle(values)
        selected.update(values[:seats[k]])
    return selected


def add_penetration(events, routes, original_types, percent, seed):
    if isinstance(percent, bool) or percent not in (20, 60, 100):
        raise ValueError("CAV percentage must be 20, 60 or 100")
    types = copy.deepcopy(original_types)
    for node in list(types.findall("vType")):
        if node.get("id") in KNOWN_TYPES:
            types.remove(node)
    originals = {t.get("id"): t for t in types.findall("vType")}
    for reference in ET.parse(str(REFERENCE)).getroot().findall("vType"):
        prefix = reference.get("id").split("_", 1)[0]
        for role, base in (("left", "vehicle.audi.a2"), ("through", "vehicle.audi.tt")):
            t = copy.deepcopy(reference)
            t.set("id", prefix + "_" + role)
            for key in ("length", "width", "height", "vClass", "guiShape"):
                if key in originals[base].attrib:
                    t.set(key, originals[base].get(key))
            types.append(t)

    groups = {}
    for event in events:
        for role in ("left", "through"):
            groups.setdefault((event["direction"], role), []).append(event[role + "_id"])
    risk_cav = _select_cav(groups, percent, "scene12-risk-types:%s" % seed)
    assignments = {}
    for event in events:
        for role in ("left", "through"):
            vid = event[role + "_id"]
            type_id = ("CAV" if vid in risk_cav else "HDV") + "_" + role
            event[role + "_type_id"] = type_id
            assignments[vid] = type_id
    for vehicle in routes.findall("vehicle"):
        vehicle.set("type", assignments[vehicle.get("id")])

    # Current background templates each request one vehicle. Do not split these
    # short flows: two flows could double insertion requests even at a low rate.
    groups = {}
    event_by_id = {e["event_id"]: e for e in events}
    for flow in routes.findall("flow"):
        begin, end, period = (float(flow.get(k)) for k in ("begin", "end", "period"))
        if not 0 < end - begin <= period or period <= 0:
            raise ValueError("Background mixture requires single-vehicle finite-period flows: " + flow.get("id"))
        event_id = int(flow.get("id").split("_")[1])
        key = (event_by_id[event_id]["direction"], flow.get("route"))
        groups.setdefault(key, []).append(flow.get("id"))
    background_cav = _select_cav(groups, percent, "scene12-background-types:%s" % seed)
    for flow in routes.findall("flow"):
        type_id = ("CAV" if flow.get("id") in background_cav else "HDV") + "_through"
        flow.set("type", type_id)
        assignments[flow.get("id") + ".0"] = type_id
    profile = dict(
        configured_cav_percent=percent, type_assignment_seed=seed,
        definition="scene5 HDV/CAV driving-behaviour mixture; all types retain existing communication/intervention",
        scope="risk vehicles and background vehicles",
        scheduled_risk_vehicles=2 * len(events), risk_cav_vehicles=len(risk_cav),
        scheduled_background_vehicles=len(routes.findall("flow")), background_cav_vehicles=len(background_cav),
        geometry_rng_unchanged=True,
        injection_note="Forced risk deployment and common intervention override part of HDV/CAV driver parameters",
    )
    return ET.tostring(types, encoding="utf-8", xml_declaration=True), profile, assignments


class RuntimeTypeMismatch(ValueError):
    pass


class TypeMonitor:
    """Deduplicate observed vehicles and compare known IDs with case assignments."""
    def __init__(self, expected=None):
        self.expected = expected or {}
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
                    raise RuntimeTypeMismatch("Live vehicle %s type=%s, expected=%s; restart using the applied case" %
                                              (vid, type_id, expected))
                self.matched.add(vid)

    def summary(self):
        classes = [driving_class(t) for t in self.types.values()]
        cav, hdv = classes.count("CAV"), classes.count("HDV")
        total, known = len(classes), cav + hdv
        return dict(counting_scope="Unique vehicles observed since Python attachment, including those already present",
                    observed_unique_vehicles=total, cav_vehicles=cav, hdv_vehicles=hdv,
                    unknown_vehicles=total - known,
                    classification_coverage=known / total if total else None,
                    observed_cav_share_among_classified=cav / known if known else None)

    def validation(self):
        return dict(status="mismatch" if self.mismatches else "matched_observed" if self.matched else "not_checked",
                    expected_vehicles=len(self.expected), matched_expected_vehicles=len(self.matched),
                    mismatched_vehicles=len(self.mismatches), mismatches=list(self.mismatches.values()),
                    scope="Observed base type IDs against case assignments; not a live configuration/parameter hash check")
