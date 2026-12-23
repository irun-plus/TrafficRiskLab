"""Configure scene8 driving-behaviour mixtures; no SUMO/OMNeT++ startup code."""
import argparse
import copy
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
from xml.dom import minidom


DEFAULT_DIRECTORY = Path("inputs/scene8")
TEMPLATES = Path(__file__).resolve().parent / "penetration_templates"
PROFILE_NAME = "scene8_penetration.json"
XML_NAMES = ("carlavtypes.rou.xml", "sumo.rou1.xml")
KNOWN_TYPES = {"HDV_car": "HDV", "HDV_truck": "HDV", "HDV_ramp": "HDV",
               "CAV_car": "CAV", "CAV_truck": "CAV", "CAV_ramp": "CAV"}


def driving_class(type_id):
    # SUMO names per-vehicle types "typeid@vehid" after setTau/minGap/decel.
    # Only known roots qualify; arbitrary CAV-prefixed types remain unknown.
    root = type_id.split("@", 1)[0] if isinstance(type_id, str) else None
    return KNOWN_TYPES.get(root, "unknown")


def _xml_bytes(root):
    # Python 3.8 does not provide ElementTree.indent().
    xml = minidom.parseString(ET.tostring(root, encoding="utf-8"))
    return b"\n".join(line for line in xml.toprettyxml(indent="  ", encoding="utf-8").splitlines()
                       if line.strip()) + b"\n"


def build_profile(cav_percent):
    """Render all inputs before writing; retain each original flow's demand and path."""
    if isinstance(cav_percent, bool) or cav_percent not in (20, 60, 100):
        raise ValueError("CAV percentage must be 20, 60 or 100")
    types = ET.parse(str(TEMPLATES / "base_types.rou.xml")).getroot()
    originals = {t.get("id"): t for t in types.findall("vType")}
    reference = ET.parse(str(TEMPLATES / "scene5_reference_types.rou.xml")).getroot()
    for t in reference.findall("vType"):
        types.append(copy.deepcopy(t))
        if t.get("id") in ("HDV_car", "CAV_car"):
            ramp = copy.deepcopy(t)
            ramp.set("id", t.get("id").replace("_car", "_ramp"))
            for key in ("length", "width", "height", "vClass", "guiShape"):
                if key in originals["vehicle.audi.tt"].attrib:
                    ramp.set(key, originals["vehicle.audi.tt"].get(key))
            types.append(ramp)

    flows = ET.parse(str(TEMPLATES / "base_flows.rou.xml")).getroot()
    kind = {"vehicle.audi.tt": "ramp", "vehicle.audi.a2": "car",
            "vehicle.carlamotors.carlacola": "truck"}
    rates = {"HDV": 0.0, "CAV": 0.0}
    for original in list(flows.findall("flow")):
        flows.remove(original)
        for prefix, fraction in (("HDV", 1 - cav_percent / 100), ("CAV", cav_percent / 100)):
            if fraction == 0:
                continue
            flow = copy.deepcopy(original)
            flow.set("id", original.get("id") + "_" + prefix)
            flow.set("type", prefix + "_" + kind[original.get("type")])
            rate = float(original.get("vehsPerHour")) * fraction
            flow.set("vehsPerHour", format(rate, ".12g"))
            rates[prefix] += rate
            flows.append(flow)
    files = {"carlavtypes.rou.xml": _xml_bytes(types), "sumo.rou1.xml": _xml_bytes(flows)}
    manifest = dict(
        schema_version=1, configured_cav_percent=cav_percent,
        definition="scene5 HDV/CAV driving-behaviour mixture; communication and intervention are not type-gated",
        reference="scene5 four driver profiles captured on 2026-10-25",
        demand_vehicles_per_hour=rates, total_demand_vehicles_per_hour=sum(rates.values()),
        communication_penetration="Veins default 1; scene8.ini unchanged",
        sha256={name: hashlib.sha256(data).hexdigest() for name, data in files.items()},
    )
    files[PROFILE_NAME] = (json.dumps(manifest, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    return files


def apply_profile(directory, cav_percent):
    """Back up existing inputs, then update their original names. Never delete files."""
    directory = Path(directory)
    files = build_profile(cav_percent)
    for name in XML_NAMES:
        if not (directory / name).is_file():
            raise FileNotFoundError(str(directory / name))
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    backup = directory / ("scene8_penetration_backup_" + stamp)
    backup.mkdir(exist_ok=False)
    for name in (*XML_NAMES, PROFILE_NAME, "scene8.ini", "simulation.sumo.cfg", "scene8.launchd.xml"):
        if (directory / name).is_file():
            shutil.copy2(str(directory / name), str(backup / name))
    for name, data in files.items():
        (directory / name).write_bytes(data)
    return backup


def load_profile(directory):
    """Verify on-disk inputs; this does not prove which files a live SUMO loaded."""
    directory = Path(directory)
    result = dict(status="missing_profile", configured_cav_percent=None,
                  config_directory=str(directory), runtime_loaded_files_verified=False)
    path = directory / PROFILE_NAME
    if not path.exists():
        return result
    try:
        profile = json.loads(path.read_text(encoding="utf-8-sig"))
        percent = profile["configured_cav_percent"]
        if isinstance(percent, bool) or percent not in (20, 60, 100) or profile["schema_version"] != 1:
            raise ValueError("Unsupported profile")
        result["declared_cav_percent"] = percent
        if any(hashlib.sha256((directory / name).read_bytes()).hexdigest() != profile["sha256"][name]
               for name in XML_NAMES):
            result["status"] = "file_hash_mismatch"
            return result
        result.update(status="verified_files", configured_cav_percent=percent, profile=profile)
    except (OSError, ValueError, KeyError, TypeError):
        result["status"] = "invalid_profile"
    return result


class PenetrationTracker:
    """Unique vehicles observed since Python attachment; unknown types stay explicit."""

    def __init__(self):
        self.types = {}

    def observe(self, vehicle_types):
        for vid, type_id in vehicle_types.items():
            if vid not in self.types or driving_class(self.types[vid]) == "unknown":
                self.types[vid] = type_id

    def summary(self):
        classes = [driving_class(t) for t in self.types.values()]
        cav, hdv, total = classes.count("CAV"), classes.count("HDV"), len(classes)
        known = cav + hdv
        return dict(
            counting_scope="Unique vehicles observed since Python attachment, including vehicles present at attachment; not all departures before attachment",
            observed_unique_vehicles=total, cav_vehicles=cav, hdv_vehicles=hdv,
            unknown_vehicles=total - known,
            observed_cav_share_among_classified=cav / known if known else None,
            classification_coverage=known / total if total else None,
        )


def main():
    parser = argparse.ArgumentParser(description="Switch scene8 HDV/CAV driving mixtures; restart simulation afterwards.")
    parser.add_argument("--cav-percent", type=int, required=True, choices=(20, 60, 100))
    parser.add_argument("--directory", type=Path, default=DEFAULT_DIRECTORY)
    args = parser.parse_args()
    backup = apply_profile(args.directory, args.cav_percent)
    print(json.dumps(dict(cav_percent=args.cav_percent, directory=str(args.directory), backup=str(backup)),
                     ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
