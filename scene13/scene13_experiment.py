# -*- coding: utf-8 -*-
"""Offline scene13 prepare/apply/aggregate. This module never starts a simulator."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
import random
import re
import xml.etree.ElementTree as ET

try:
    from .scene13_penetration import add_penetration
except ImportError:
    from scene13_penetration import add_penetration

DEFAULT_SOURCE = Path("inputs/scene13")
MANIFEST_NAME = "scene13_events.json"
LIVE_FILES = ("carlavtypes.rou.xml", "myroutes.rou.xml", "simulation.sumo.cfg", "scene13.ini")
ASSETS = ("road.net.xml", "scene13.launchd.xml")
ROUTES = {
    "eastbound": "-22#0 -22#1 -22#2 -22#3 -22#4 -9 -0#0 -0#1 -0#2 -0#3".split(),
    "westbound": "0#3 0#2 0#1 0#0 9 22#4 22#3 22#2 22#1 22#0".split(),
}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def digest(payload):
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False, allow_nan=False).encode("utf-8")).hexdigest()


def _checked_names(mapping, allowed, label):
    if set(mapping) != set(allowed):
        raise ValueError("Unexpected %s file list" % label)


def load_manifest(case_dir, *, allow_ini_revision=False):
    """Validate inputs; diagnostic callers may derive a new identity for INI edits.

    Formal callers remain strict. A diagnostic revision changes no disk files
    and must be saved alongside the actual inputs by its caller.
    """
    case_dir = Path(case_dir)
    manifest_path = case_dir / MANIFEST_NAME if case_dir.is_dir() else case_dir
    directory = manifest_path.parent
    data = json.loads(manifest_path.read_text(encoding="utf-8-sig"))
    payload = dict(data)
    supplied = payload.pop("case_id", None)
    if supplied != digest(payload):
        raise ValueError("Case identity does not match manifest content")
    if data.get("schema_version") != 1 or not data.get("events"):
        raise ValueError("Unsupported or empty scene13 manifest")
    _checked_names(data.get("input_hashes", {}), LIVE_FILES, "input")
    _checked_names(data.get("asset_hashes", {}), ASSETS, "asset")
    ini_revision = None
    for collection in ("input_hashes", "asset_hashes"):
        for name, expected in data[collection].items():
            if not (directory / name).is_file():
                raise ValueError("Case %s hash mismatch: %s" % (collection, name))
            actual = sha256(directory / name)
            if actual != expected:
                if allow_ini_revision and collection == "input_hashes" and name == "scene13.ini":
                    ini_revision = dict(recorded_case_id=supplied,recorded_ini_sha256=expected,
                                        actual_ini_sha256=actual,scope="diagnostic_only")
                else:
                    raise ValueError("Case %s hash mismatch: %s" % (collection, name))
    if ini_revision is not None:
        data["input_hashes"] = dict(data["input_hashes"], **{"scene13.ini": ini_revision["actual_ini_sha256"]})
        data["ini_revision"] = ini_revision
        data.pop("case_id")
        data["case_id"] = digest(data)
    return data


def verify_live(case, directory):
    """Read disk only. Running SUMO/OMNeT parameters cannot be proved here."""
    manifest = load_manifest(case)
    directory = Path(directory)
    for collection in ("input_hashes", "asset_hashes"):
        for name, expected in manifest[collection].items():
            if not (directory / name).is_file() or sha256(directory / name) != expected:
                raise ValueError("Applied disk file hash mismatch: " + name)
    applied = directory / MANIFEST_NAME
    if not applied.is_file() or load_manifest(applied)["case_id"] != manifest["case_id"]:
        raise ValueError("Applied manifest does not match the requested case")
    return dict(status="matched_disk_inputs", case_id=manifest["case_id"],
                running_parameters_verified=False,
                scope="Files on disk only; restart simulators to load these inputs")


def _lanes(net):
    return {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}


def _allows(lane, vehicle_class="passenger"):
    denied = lane.get("disallow", "").split()
    allowed = lane.get("allow")
    return "all" not in denied and vehicle_class not in denied and (
        allowed is None or "all" in allowed.split() or vehicle_class in allowed.split())


def _connection(net, lane_id, to_edge, vehicle_class="passenger"):
    """Trace all internal lanes and the exit lane for a real SUMO connection."""
    lanes = _lanes(net)
    edge_id, index = lane_id.rsplit("_", 1)
    links = [c for c in net.findall("connection") if c.get("from") == edge_id and
             c.get("fromLane") == index and c.get("to") == to_edge]
    for link in sorted(links, key=lambda c: int(c.get("toLane"))):
        internal, seen, current = [], set(), link
        while current.get("via"):
            via = current.get("via")
            if via in seen or via not in lanes:
                raise ValueError("Invalid internal lane chain: " + via)
            seen.add(via)
            internal.append(via)
            via_edge, via_index = via.rsplit("_", 1)
            candidates = [c for c in net.findall("connection") if c.get("from") == via_edge and
                          c.get("fromLane") == via_index and c.get("to") == to_edge]
            if len(candidates) != 1:
                raise ValueError("Missing/ambiguous internal connection: " + via)
            current = candidates[0]
        outgoing = to_edge + "_" + current.get("toLane")
        chain = [lane_id] + internal + [outgoing]
        if all(l in lanes and _allows(lanes[l], vehicle_class) for l in chain):
            return outgoing, internal
    raise ValueError("No legal connection: %s -> %s" % (lane_id, to_edge))


def _route_distance(net, edges, lane_index, depart_pos):
    """Distance to exit edge rear clearance; 4.5m car plus 1m clearance."""
    lanes = _lanes(net)
    lane = edges[0] + "_" + str(lane_index)
    remaining = float(lanes[lane].get("length")) - depart_pos
    if remaining < 0 or depart_pos < 0:
        raise ValueError("Departure position is outside approach lane")
    chain = [lane]
    for index, next_edge in enumerate(edges[1:], 1):
        lane, internals = _connection(net, lane, next_edge)
        chain.extend(internals + [lane])
        remaining += sum(float(lanes[l].get("length")) for l in internals)
        if index < len(edges) - 1:
            remaining += float(lanes[lane].get("length"))
    return remaining + 5.5, chain


def generate_events(source, count=20, seed=7):
    if isinstance(count, bool) or not isinstance(count, int) or count < 1 or count > 23:
        raise ValueError("Event count must fit complete 22s windows before end_time=600 (1..23)")
    net = ET.parse(Path(source) / "road.net.xml").getroot()
    lanes = _lanes(net)
    rng = random.Random(seed)
    events = []
    for i in range(count):
        direction = "eastbound" if i % 2 == 0 else "westbound"
        edges = ROUTES[direction]
        gap, risk_speed = rng.uniform(12.5, 13.5), rng.uniform(4.8, 5.2)
        # Kinematic margin for a finite lane-change fault plus the existing
        # one-second architecture reporting interval; not collision validation.
        hold=max(rng.uniform(4.5,5.0),gap/(9.0-risk_speed)+1.0)
        risk_pos = float(lanes[edges[0] + "_1"].get("length")) - 8.0
        ego_pos = risk_pos - 4.5 - gap
        distance, chain = _route_distance(net, edges, 0, ego_pos)
        _route_distance(net, edges, 1, risk_pos)
        start = 20.0 + 25.0 * i
        events.append(dict(event_id=i + 1, direction=direction,
                           ego_id="s13_ego_%02d" % (i + 1), risk_id="s13_risk_%02d" % (i + 1),
                           approach_edge=edges[0], bridge_entry_edge=edges[1], exit_edge=edges[-1],
                           route_edges=list(edges), start_time=start, deployment_deadline=start + 5.0,
                           window_s=22.0, ego_speed=9.0, risk_speed=risk_speed, gap_m=gap,
                           risk_hold_s=hold, risk_max_speed_lat=3.5,ego_depart_pos=ego_pos, risk_depart_pos=risk_pos,
                           ego_lane=0, risk_lane=1, speed_limit=10.0,
                           remaining_distance_m=distance, remaining_lane_chain=chain,
                           distance_basis="Actual lane/internal lengths from ego departure to exit-edge start + 4.5m vehicle + 1m rear clearance",
                           t_ideal=distance / 10.0 + 1.0, t_max=distance / 10.0 + 11.0))
    return events


def _xml_bytes(root):
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def _configure_ini(text, seed):
    replacements = [(r"(?m)^sim-time-limit\s*=.*$", "sim-time-limit = 600s # scene13 event schedule"),
                    (r"(?m)^\*\.manager\.seed\s*=.*$", "*.manager.seed = %d" % seed),
                    (r"(?m)^([ \t]*\*\.manager\.autoShutdown[ \t]*=[ \t]*)(?:true|false)([ \t]*(?:#.*)?)$", r"\g<1>false\g<2>")]
    for pattern, replacement in replacements:
        text, changes = re.subn(pattern, replacement, text)
        if changes != 1:
            raise ValueError("Expected exactly one scene13.ini setting: " + pattern)
    if re.search(r"(?m)^seed-set\s*=", text):
        text = re.sub(r"(?m)^seed-set\s*=.*$", "seed-set = %d" % seed, text)
    else:
        text = text.replace("[General]", "[General]\nseed-set = %d" % seed, 1)
    return text


def validate_case_inputs(directory, network_source=None):
    """Validate every explicit route/lane/type, without simulator execution."""
    directory = Path(directory)
    network_source = Path(network_source) if network_source is not None else directory
    net_path = directory / "road.net.xml"
    net = ET.parse(net_path if net_path.exists() else network_source / "road.net.xml").getroot()
    lanes = _lanes(net)
    routes = ET.parse(directory / "myroutes.rou.xml").getroot()
    types = ET.parse(directory / "carlavtypes.rou.xml").getroot()
    known_types = {n.get("id"): n for n in types.findall("vType")}
    if len(known_types) != len(types.findall("vType")) or routes.findall("vType"):
        raise ValueError("Duplicate or misplaced vType definitions")
    definitions = {r.get("id"): r.get("edges", "").split() for r in routes.findall("route")}
    seen, previous = set(), -1.0
    for actor in routes.findall("vehicle"):
        vid, edges = actor.get("id"), definitions.get(actor.get("route"))
        type_node = known_types.get(actor.get("type"))
        if vid in seen or not edges or type_node is None:
            raise ValueError("Unknown route/type or duplicate vehicle: " + str(vid))
        seen.add(vid)
        if float(actor.get("depart")) < previous:
            raise ValueError("Vehicles must be sorted by departure time")
        previous = float(actor.get("depart"))
        lane = edges[0] + "_" + actor.get("departLane")
        if lane not in lanes or not _allows(lanes[lane], type_node.get("vClass", "passenger")):
            raise ValueError("Invalid departure lane: " + lane)
        if not 0 <= float(actor.get("departPos")) <= float(lanes[lane].get("length")):
            raise ValueError("Departure position is outside lane: " + vid)
        for next_edge in edges[1:]:
            lane, _ = _connection(net, lane, next_edge, type_node.get("vClass", "passenger"))
    return len(seen)


def prepare_case(source, output, count=20, seed=7, cav_percent=20):
    source, output = Path(source), Path(output)
    events = generate_events(source, count, seed)
    routes = ET.Element("routes")
    for direction, edges in ROUTES.items():
        ET.SubElement(routes, "route", id="bridge_" + direction, edges=" ".join(edges))
    actors = []
    for event in events:
        for role in ("ego", "risk"):
            actors.append(ET.Element("vehicle", id=event[role + "_id"], route="bridge_" + event["direction"],
                                     depart="%.9f" % event["start_time"], departLane=str(event[role + "_lane"]),
                                     departPos="%.9f" % event[role + "_depart_pos"], departSpeed="%.9f" % event[role + "_speed"],
                                     speedFactor="1"))
        for lane in (0, 1):
            for j in range(9):
                depart = event["start_time"] + 8.0 + j * 1.4 + lane * 0.7
                actors.append(ET.Element("vehicle", id="s13_bg_%02d_%d_%02d" % (event["event_id"], lane, j + 1),
                                         route="bridge_" + event["direction"], depart="%.9f" % depart,
                                         departLane=str(lane), departPos="0", departSpeed="5"))
    routes.extend(sorted(actors, key=lambda node: (float(node.get("depart")), node.get("id"))))
    type_bytes, profile, assignments = add_penetration(
        events, routes, ET.parse(source / "carlavtypes.rou.xml").getroot(), cav_percent, seed)
    cfg = ET.parse(source / "simulation.sumo.cfg").getroot()
    cfg.find("time/end").set("value", "600")
    # Keep the existing port, client count, step length and processing settings.
    random_node = cfg.find("random_number")
    if random_node is None:
        random_node = ET.SubElement(cfg, "random_number")
    seed_node = random_node.find("seed")
    if seed_node is None:
        seed_node = ET.SubElement(random_node, "seed")
    seed_node.set("value", str(seed))
    ini = _configure_ini((source / "scene13.ini").read_text(encoding="utf-8-sig"), seed)
    payloads = {"carlavtypes.rou.xml": type_bytes, "myroutes.rou.xml": _xml_bytes(routes),
                "simulation.sumo.cfg": _xml_bytes(cfg), "scene13.ini": ini.encode("utf-8")}
    manifest = dict(schema_version=1, seed=seed, cav_percent=cav_percent, target_events=count,
                    end_time=600, events=events, vehicle_type_assignments=assignments, penetration=profile,
                    input_hashes={name: hashlib.sha256(value).hexdigest() for name, value in payloads.items()},
                    asset_hashes={name: sha256(source / name) for name in ASSETS},
                    baseline_status="unverified_geometry_only",
                    completion_basis="Ego rear clears exit-edge start by 1m, then remains clear for 1s")
    manifest["case_id"] = digest(manifest)
    output.mkdir(parents=True, exist_ok=False)
    for name, value in payloads.items():
        (output / name).write_bytes(value)
    for name in ASSETS:
        (output / name).write_bytes((source / name).read_bytes())
    (output / MANIFEST_NAME).write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    load_manifest(output)
    validate_case_inputs(output)
    return output


def apply_case(case, source=DEFAULT_SOURCE):
    case, source = Path(case).resolve(), Path(source).resolve()
    if case == source:
        raise ValueError("Case and live directory must differ")
    manifest = load_manifest(case)
    for name, expected in manifest["asset_hashes"].items():
        if not (source / name).is_file() or sha256(source / name) != expected:
            raise ValueError("Live network/launch asset changed: " + name)
    validate_case_inputs(case)
    original = {p.name: p.read_bytes() for p in source.iterdir() if p.is_file()}
    backup = source / ("scene13_backup_" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    backup.mkdir(exist_ok=False)
    for name, content in original.items():
        (backup / name).write_bytes(content)
    inventory = dict(created_at=datetime.now().isoformat(), source_directory=str(source),
                     replacing_with_case_id=manifest["case_id"],
                     original_hashes={name: hashlib.sha256(content).hexdigest() for name, content in original.items()},
                     scope="All original top-level regular files, including the previous manifest when present")
    (backup / "backup_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, expected in inventory["original_hashes"].items():
        if sha256(backup / name) != expected:
            raise RuntimeError("Backup verification failed before application: " + name)
    # Every old file has been backed up before any input is overwritten.
    for name in LIVE_FILES + (MANIFEST_NAME,):
        (source / name).write_bytes((case / name).read_bytes())
    verify_live(case, source)
    return backup


def aggregate_results(root, output):
    reports = sorted(Path(root).rglob("summary.json"))
    keys = ["path", "case_id", "mode", "status", "run_status", "provisional", "complete", "formal_complete",
            "N", "Ns", "R", "S", "N_scored", "N_complete_window", "baseline_accepted", "target_reached",
            "configured_cav_percent", "observed_cav_share", "S_safety", "S_performance", "S_comfort"]
    with Path(output).open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for path in reports:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
            row = {key: data.get(key) for key in keys}
            row["path"] = str(path)
            row["configured_cav_percent"] = (data.get("penetration") or {}).get("configured_cav_percent", data.get("cav_percent"))
            row["observed_cav_share"] = (data.get("traffic_penetration") or {}).get("observed_cav_share_among_classified")
            writer.writerow(row)
    return len(reports)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    prepare = commands.add_parser("prepare")
    prepare.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    prepare.add_argument("--output", type=Path, required=True)
    prepare.add_argument("--events", type=int, default=20)
    prepare.add_argument("--seed", type=int, default=7)
    prepare.add_argument("--cav-percent", type=int, choices=(20, 60, 100), default=None)
    apply = commands.add_parser("apply")
    apply.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    apply.add_argument("--case", type=Path, required=True)
    aggregate = commands.add_parser("aggregate")
    aggregate.add_argument("--root", type=Path, required=True)
    aggregate.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "prepare":
        if args.cav_percent is not None:
            print(prepare_case(args.source, args.output, args.events, args.seed, args.cav_percent))
        else:
            args.output.mkdir(parents=True, exist_ok=False)
            for percent in (20, 60, 100):
                print(prepare_case(args.source, args.output / ("cav_%03d" % percent), args.events, args.seed, percent))
    elif args.command == "apply":
        print("Original inputs backed up to:", apply_case(args.case, args.source))
    else:
        print("Reports aggregated:", aggregate_results(args.root, args.output))


if __name__ == "__main__":
    main()
