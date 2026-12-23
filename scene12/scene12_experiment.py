# -*- coding: utf-8 -*-
"""Offline scene12 case preparation/application/aggregation. Never starts a simulator."""
import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import random
import re
from datetime import datetime
import xml.etree.ElementTree as ET
try:
    from .scene12_penetration import add_penetration
except ImportError:
    from scene12_penetration import add_penetration

DEFAULT_SOURCE = Path("inputs/scene12")
SCENE_DIR = Path(__file__).resolve().parent
LIVE_FILES = ("sumo.rou1.xml", "simulation.sumo.cfg", "scene12.ini")
ASSETS = ("road.net.xml", "carlavtypes.rou.xml")
DIRECTIONS = [
    ("west", "north", "-0", "-2", "2", "-3"),
    ("north", "east", "-2", "1", "-1", "0"),
    ("east", "south", "1", "3", "-3", "2"),
    ("south", "west", "3", "-0", "0", "-1"),
]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def digest(payload):
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False, allow_nan=False).encode("utf-8")).hexdigest()


def load_manifest(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    check = dict(data)
    supplied = check.pop("manifest_id", None)
    if supplied != digest(check):
        raise ValueError("事件清单指纹不符，不能复用被修改的配对参数")
    if not data.get("events"):
        raise ValueError("事件清单为空")
    return data


def _poly_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _intersection(left, through):
    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]
    dl = 0.0
    for a, b in zip(left, left[1:]):
        r = (b[0] - a[0], b[1] - a[1])
        dt = 0.0
        for c, d in zip(through, through[1:]):
            s = (d[0] - c[0], d[1] - c[1])
            den = cross(r, s)
            if abs(den) > 1e-9:
                q = (c[0] - a[0], c[1] - a[1])
                t, u = cross(q, s) / den, cross(q, r) / den
                if 0 <= t <= 1 and 0 <= u <= 1:
                    return ([a[0] + t * r[0], a[1] + t * r[1]],
                            dl + t * math.hypot(*r), dt + u * math.hypot(*s))
            dt += math.hypot(*s)
        dl += math.hypot(*r)
    raise ValueError("所选两条合法连接不存在几何交点")


def _connection_geometry(net, incoming_lane, outgoing_edge):
    lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
    edge, index = incoming_lane.rsplit("_", 1)
    connections = net.findall("connection")
    points, length, seen = [], 0.0, set()
    while True:
        connection = next((c for c in connections if c.get("from") == edge and
                           c.get("fromLane") == index and c.get("to") == outgoing_edge), None)
        if connection is None:
            raise ValueError("缺少合法连接: %s -> %s" % (incoming_lane, outgoing_edge))
        via = connection.get("via")
        if not via:
            break
        if via in seen:
            raise ValueError("内部车道连接形成循环")
        seen.add(via)
        lane = lanes[via]
        part = [tuple(map(float, point.split(",")[:2])) for point in lane.get("shape").split()]
        points.extend(part[1:] if points and points[-1] == part[0] else part)
        length += float(lane.get("length"))
        edge, index = via.rsplit("_", 1)
    return points, length


def _lane_allows(lane, vehicle_class):
    disallow = lane.get("disallow")
    if disallow is not None:
        return "all" not in disallow.split() and vehicle_class not in disallow.split()
    allow = lane.get("allow")
    return allow is None or vehicle_class in allow.split()


def _connection_lane_ids(net, incoming_lane, outgoing_edge):
    """Include entry, every internal lane and the actual exit lane."""
    edge, index = incoming_lane.rsplit("_", 1)
    links = {(c.get("from"), c.get("fromLane"), c.get("to")): c for c in net.findall("connection")}
    chain, seen = [incoming_lane], set()
    while True:
        link = links.get((edge, index, outgoing_edge))
        if link is None:
            raise ValueError("缺少连接: %s -> %s" % (incoming_lane, outgoing_edge))
        via = link.get("via")
        if not via:
            chain.append(outgoing_edge + "_" + link.get("toLane"))
            return chain
        if via in seen:
            raise ValueError("内部车道连接形成循环")
        seen.add(via)
        chain.append(via)
        edge, index = via.rsplit("_", 1)


def legal_connection_lanes(net, incoming_edge, outgoing_edge, vehicle_class="passenger"):
    """A geometric link is usable only if its complete path permits the class."""
    lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
    candidates = {incoming_edge + "_" + c.get("fromLane") for c in net.findall("connection")
                  if c.get("from") == incoming_edge and c.get("to") == outgoing_edge}
    legal = []
    for candidate in sorted(candidates, key=lambda lane: int(lane.rsplit("_", 1)[1])):
        chain = _connection_lane_ids(net, candidate, outgoing_edge)
        if all(lane in lanes and _lane_allows(lanes[lane], vehicle_class) for lane in chain):
            legal.append(candidate)
    return legal


def _validate_departures(net, routes, types):
    """Offline check of this scene's two-edge vehicle/flow departure routes."""
    definitions = {r.get("id"): r.get("edges", "").split() for r in routes.findall("route")}
    classes = {t.get("id"): t.get("vClass", "passenger") for t in types.findall("vType")}
    checked, cache = 0, {}
    for actor in routes:
        if actor.tag not in ("vehicle", "flow"):
            continue
        path = definitions.get(actor.get("route"), [])
        if len(path) != 2:
            raise ValueError("scene12车辆应引用两条边的路线: " + actor.get("id", ""))
        type_id = actor.get("type", "DEFAULT_VEHTYPE")
        if type_id != "DEFAULT_VEHTYPE" and type_id not in classes:
            raise ValueError("未知车辆类型: " + type_id)
        vclass = classes.get(type_id, "passenger")
        key = (path[0], path[1], vclass)
        if key not in cache:
            cache[key] = legal_connection_lanes(net, *key)
        departure = actor.get("departLane", "first")
        if departure.isdigit():
            valid = path[0] + "_" + departure in cache[key]
        else:
            valid = departure in ("random", "free", "allowed", "best", "first") and bool(cache[key])
        if not valid:
            raise ValueError("Invalid departLane: vehicle/flow=%s lane=%s_%s vClass=%s route=%s" %
                             (actor.get("id"), path[0], departure, vclass, actor.get("route")))
        checked += 1
    return checked


def validate_case_inputs(directory, network_source=None):
    """Read-only validation; missing fixed assets can be read from live source."""
    directory = Path(directory)
    source = Path(network_source) if network_source is not None else directory
    def locate(name):
        candidate = directory / name
        return candidate if candidate.exists() else source / name
    return _validate_departures(ET.parse(locate("road.net.xml")).getroot(),
                                ET.parse(directory / "sumo.rou1.xml").getroot(),
                                ET.parse(locate("carlavtypes.rou.xml")).getroot())


def generate_events(source, count=20, seed=7):
    if count < 1:
        raise ValueError("事件数必须为正整数")
    source = Path(source)
    net = ET.parse(source / "road.net.xml").getroot()
    lanes = {lane.get("id"): lane for edge in net.findall("edge") for lane in edge.findall("lane")}
    types = ET.parse(source / "carlavtypes.rou.xml").getroot()
    lengths = {t.get("id"): float(t.get("length", "5")) for t in types.findall("vType")}
    classes = {t.get("id"): t.get("vClass", "passenger") for t in types.findall("vType")}
    through_options = []
    for _, _, le, te, lo, to in DIRECTIONS:
        if le + "_4" not in legal_connection_lanes(net, le, lo, classes["vehicle.audi.a2"]):
            raise ValueError("左转风险车没有合法的预定机动车连接: " + le)
        candidates = legal_connection_lanes(net, te, to, classes["vehicle.audi.tt"])
        if not candidates:
            raise ValueError("直行风险车没有合法机动车连接: " + te)
        through_options.append(candidates)
    rng = random.Random(seed)
    # Keep the existing phase draws even when only one motorized straight lane
    # exists, minimizing unrelated changes to seeded speeds and arrival times.
    phases = [rng.randrange(max(2, len(options))) for options in through_options]
    occurrences = [0] * 4
    events = []
    for i in range(count):
        direction = i % 4
        left_name, through_name, le, te, lo, to = DIRECTIONS[direction]
        occurrence = occurrences[direction]
        occurrences[direction] += 1
        options = through_options[direction]
        ll, tl = le + "_4", options[(occurrence + phases[direction]) % len(options)]
        lp, llen = _connection_geometry(net, ll, lo)
        tp, tlen = _connection_geometry(net, tl, to)
        point, ld, td = _intersection(lp, tp)
        ld *= llen / _poly_length(lp)
        td *= tlen / _poly_length(tp)
        left_length = lengths["vehicle.audi.a2"]
        through_length = lengths["vehicle.audi.tt"]
        for _ in range(100):
            ls, ts = rng.uniform(8.5, 11.5), rng.uniform(9.0, 12.0)
            arrival = rng.uniform(3.3, 4.2)
            offsets = (0.0, rng.choice((-0.10, -0.05, 0.0, 0.05, 0.10)))
            lm = ls * (arrival - offsets[0]) - ld - left_length / 2
            tm = ts * (arrival - offsets[1]) - td - through_length / 2
            if 5 <= lm <= 45 and 5 <= tm <= 45:
                break
        else:
            raise ValueError("无法在边界内构造预计到达时刻一致的交叉冲突")
        number = occurrence + 1
        e = dict(event_id=i + 1, direction=direction,
                 name=left_name + "_left_vs_" + through_name + "_through",
                 left_id="risk_%s_left_%02d" % (left_name, number),
                 through_id="risk_%s_through_%02d" % (through_name, number),
                 left_route="risk_left_" + left_name + "_" + DIRECTIONS[(direction + 1) % 4][0],
                 through_route="risk_through_" + through_name + "_" + DIRECTIONS[(direction + 3) % 4][0],
                 left_lane=ll, through_lane=tl, left_outgoing=lo, through_outgoing=to,
                 left_margin=lm, through_margin=tm, left_speed=ls, through_speed=ts,
                 left_length=left_length, through_length=through_length,
                 left_offset=offsets[0], through_offset=offsets[1],
                 left_conflict_distance=ld, through_conflict_distance=td,
                 left_internal_length=llen, through_internal_length=tlen,
                 conflict_point=point, planned_arrival_s=arrival,
                 stage_time=10.0 + 30.0 * i, release_delay=0.3,
                 observation_s=12.0, clear_distance_m=10.0, hold_time_s=1.0)
        for role in ("left", "through"):
            if e[role + "_margin"] >= float(lanes[e[role + "_lane"]].get("length")):
                raise ValueError("初始距离超出进口车道")
        events.append(e)
    return events


def _xml_bytes(root):
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def prepare_case(source, output, count=20, seed=7, cav_percent=None):
    source, output = Path(source), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    events = generate_events(source, count, seed)
    old_routes = ET.parse(source / "sumo.rou1.xml").getroot()
    previous = source / "scene12_events.json"
    if previous.exists():
        base = load_manifest(previous)
        route_defs = base["route_definitions"]
        templates = base["background_templates"]
    else:
        route_defs = [ET.tostring(n, encoding="unicode") for n in old_routes.findall("route")]
        templates = [ET.tostring(n, encoding="unicode") for n in old_routes.findall("flow")]
    routes = ET.Element("routes")
    for text in route_defs:
        routes.append(ET.fromstring(text))
    actors = []
    for e in events:
        for role, type_id in (("left", "vehicle.audi.a2"), ("through", "vehicle.audi.tt")):
            actors.append(ET.Element("vehicle", id=e[role + "_id"], type=type_id,
                                     route=e[role + "_route"], depart="%.2f" % e["stage_time"],
                                     departLane=e[role + "_lane"].rsplit("_", 1)[1],
                                     departSpeed="0", color="255,255,0"))
        for text in templates:
            flow = ET.fromstring(text)
            if not flow.get("id").endswith("_after_" + str(e["direction"] + 1)):
                continue
            shift = e["stage_time"] - (10 + 30 * e["direction"])
            flow.set("id", "s12_%03d_" % e["event_id"] + flow.get("id"))
            for key in ("begin", "end"):
                flow.set(key, "%.2f" % (float(flow.get(key)) + shift))
            actors.append(flow)
    actors.sort(key=lambda a: float(a.get("depart", a.get("begin", "0"))))
    routes.extend(actors)
    defined = {n.get("id") for n in routes.findall("route")}
    if any(n.get("route") not in defined for n in actors):
        raise ValueError("生成车辆引用了不存在的路线")
    end = events[-1]["stage_time"] + 30.0
    cfg = ET.parse(source / "simulation.sumo.cfg").getroot()
    cfg.find("time/end").set("value", "%g" % end)
    random_node = cfg.find("random_number")
    if random_node is None:
        random_node = ET.SubElement(cfg, "random_number")
    seed_node = random_node.find("seed")
    if seed_node is None:
        seed_node = ET.SubElement(random_node, "seed")
    seed_node.set("value", str(seed))
    ini = (source / "scene12.ini").read_text(encoding="utf-8-sig")
    ini, changes = re.subn(r"(?m)^sim-time-limit\s*=.*$", "sim-time-limit = %gs # scene12 generated event schedule" % end, ini)
    if changes != 1:
        raise ValueError("scene12.ini 应有一个 sim-time-limit")
    ini, changes = re.subn(r"(?m)^\*\.manager\.seed\s*=.*$", "*.manager.seed = %d" % seed, ini)
    if changes != 1:
        raise ValueError("scene12.ini 应有一个 *.manager.seed")
    if re.search(r"(?m)^seed-set\s*=", ini):
        ini = re.sub(r"(?m)^seed-set\s*=.*$", "seed-set = %d" % seed, ini)
    else:
        ini = ini.replace("[General]", "[General]\nseed-set = %d" % seed, 1)
    # Event schedules have empty intervals; Veins must keep stepping until
    # sim-time-limit rather than stop when the current vehicles have all left.
    ini, changes = re.subn(r"(?m)^([ \t]*\*\.manager\.autoShutdown[ \t]*=[ \t]*)(?:true|false)([ \t]*(?:#.*)?)$",
                           r"\g<1>false\g<2>", ini)
    if changes != 1:
        raise ValueError("scene12.ini 应有一个 *.manager.autoShutdown 布尔设置")
    payloads = {"sumo.rou1.xml": _xml_bytes(routes), "simulation.sumo.cfg": _xml_bytes(cfg),
                "scene12.ini": ini.encode("utf-8")}
    profile, assignments = None, None
    if cav_percent is not None:
        type_bytes, profile, assignments = add_penetration(
            events, routes, ET.parse(source / "carlavtypes.rou.xml").getroot(), cav_percent, seed)
        payloads["carlavtypes.rou.xml"] = type_bytes
        payloads["sumo.rou1.xml"] = _xml_bytes(routes)
    _validate_departures(ET.parse(source / "road.net.xml").getroot(), routes,
                         ET.fromstring(payloads["carlavtypes.rou.xml"]) if cav_percent is not None else
                         ET.parse(source / "carlavtypes.rou.xml").getroot())
    assets = ("road.net.xml",) if profile is not None else ASSETS
    manifest = dict(schema_version=1, seed=seed, event_target=count, end_time=end,
                    events=events, route_definitions=route_defs, background_templates=templates,
                    asset_hashes={n: sha256(source / n) for n in assets},
                    input_hashes={n: hashlib.sha256(content).hexdigest() for n, content in payloads.items()},
                    source_directory=str(source.resolve()),
                    baseline_status="unverified_geometry_only")
    if profile is not None:
        manifest.update(schema_version=2, penetration=profile, vehicle_type_assignments=assignments)
    manifest["manifest_id"] = digest(manifest)
    for name, content in payloads.items():
        (output / name).write_bytes(content)
    (output / "scene12_events.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return output


def apply_case(case, source=DEFAULT_SOURCE):
    case, source = Path(case).resolve(), Path(source).resolve()
    if case == source:
        raise ValueError("案例目录不能与应用目录相同")
    manifest = load_manifest(case / "scene12_events.json")
    for name, expected in manifest["asset_hashes"].items():
        if sha256(source / name) != expected:
            raise ValueError("路网/车型已变化: " + name)
    for name, expected in manifest["input_hashes"].items():
        if sha256(case / name) != expected:
            raise ValueError("待应用文件指纹不符: " + name)
    validate_case_inputs(case, source)
    backup = source / ("scene12_backup_" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    backup.mkdir(exist_ok=False)
    names = tuple(manifest["input_hashes"]) + ("scene12_events.json",)
    for name in names:
        if (source / name).exists():
            (backup / name).write_bytes((source / name).read_bytes())
    # 所有源文件完成备份后才应用；不删除任何文件。
    for name in names:
        (source / name).write_bytes((case / name).read_bytes())
    for name, expected in manifest["input_hashes"].items():
        if sha256(source / name) != expected:
            raise RuntimeError("应用后指纹核对失败，原文件保存在 " + str(backup))
    return backup


def aggregate_results(root, output):
    output = Path(output)
    reports = sorted(Path(root).rglob("summary.json"))
    with output.open("x", newline="", encoding="utf-8-sig") as stream:
        keys = ["path", "manifest_id", "mode", "status", "N", "Ns", "R", "S", "baseline_accepted", "target_reached",
                "configured_cav_percent", "observed_cav_share", "S_safety", "S_performance", "S_comfort"]
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for path in reports:
            data = json.loads(path.read_text(encoding="utf-8"))
            row = {key: data.get(key) for key in keys}
            row["path"] = str(path)
            row["configured_cav_percent"] = (data.get("penetration") or {}).get("configured_cav_percent")
            row["observed_cav_share"] = data.get("traffic_penetration", {}).get("observed_cav_share_among_classified")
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
    prepare.add_argument("--runs", type=int, default=1)
    prepare.add_argument("--cav-percent", type=int, choices=(20, 60, 100),
                         help="HDV/CAV mixture for both risk and background vehicles; omitted keeps legacy inputs")
    apply = commands.add_parser("apply")
    apply.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    apply.add_argument("--case", type=Path, required=True)
    aggregate = commands.add_parser("aggregate")
    aggregate.add_argument("--root", type=Path, required=True)
    aggregate.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "prepare":
        if args.runs < 1:
            parser.error("--runs 必须为正整数")
        if args.runs == 1:
            print(prepare_case(args.source, args.output, args.events, args.seed, args.cav_percent))
        else:
            args.output.mkdir(parents=True, exist_ok=False)
            with (args.output / "cases.csv").open("x", newline="", encoding="utf-8-sig") as stream:
                writer = csv.writer(stream)
                writer.writerow(["run", "seed", "case", "manifest_id"])
                for i in range(args.runs):
                    case = prepare_case(args.source, args.output / ("run_%04d" % (i + 1)), args.events, args.seed + i,
                                        args.cav_percent)
                    writer.writerow([i + 1, args.seed + i, str(case.resolve()),
                                     load_manifest(case / "scene12_events.json")["manifest_id"]])
            print("Prepared %d independent cases; no simulators started" % args.runs)
    elif args.command == "apply":
        print("Original files backed up to:", apply_case(args.case, args.source))
    else:
        print("Reports aggregated:", aggregate_results(args.root, args.output))


if __name__ == "__main__":
    main()
