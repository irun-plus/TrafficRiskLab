# -*- coding: utf-8 -*-
"""Scene12 paired baseline/joint assessment. Connects only to a user-started SUMO."""
import argparse
import csv
import json
import logging
import math
import os
from pathlib import Path
import sys
from dataclasses import asdict, replace
from datetime import datetime

if os.environ.get("SUMO_HOME"):
    sys.path.insert(0, str(Path(os.environ["SUMO_HOME"]) / "tools"))
import traci
try:
    from . import risk_left_collision_omnet as original
    from .scene12_experiment import DEFAULT_SOURCE, ASSETS, LIVE_FILES, load_manifest, sha256
    from .scene12_scoring import CompositeScoreConfig, VehicleSample, ScoreModel
    from .scene12_penetration import TypeMonitor, RuntimeTypeMismatch, driving_class
    from .scene12_braking import WarningBrakeController, load_braking_paths
except ImportError:
    import risk_left_collision_omnet as original
    from scene12_experiment import DEFAULT_SOURCE, ASSETS, LIVE_FILES, load_manifest, sha256
    from scene12_scoring import CompositeScoreConfig, VehicleSample, ScoreModel
    from scene12_penetration import TypeMonitor, RuntimeTypeMismatch, driving_class
    from scene12_braking import WarningBrakeController, load_braking_paths

RESULT_ROOT = Path(__file__).resolve().parent / "eval_results"


def classify_outcome(complete_window, warned_and_intervened, both_completed, collision):
    return dict(valid=bool(complete_window),
                success=bool(complete_window and warned_and_intervened and both_completed and not collision))


class EventLedger:
    def __init__(self, target=20, mode="joint"):
        self.target, self.mode, self.rows = target, mode, []

    def add(self, row):
        if self.summary()["target_reached"]:
            return False
        if any(r["event_id"] == row["event_id"] for r in self.rows):
            raise ValueError("同一事件不能重复计数")
        self.rows.append(row)
        return True

    def summary(self):
        valid = [r for r in self.rows if r.get("valid")]
        n = len(valid)
        ns = sum(bool(r.get("success")) for r in valid)
        passed = [r["event_id"] for r in valid if r.get("pair_collision")]
        mean = lambda key: sum(r.get(key, 0.0) for r in valid) / n if n else None
        return dict(mode=self.mode, N=n, Ns=ns if self.mode == "joint" else None,
                    R=ns / n if n and self.mode == "joint" else None,
                    S=mean("total_score"), S_safety=mean("safety_score"),
                    S_performance=mean("performance_score"), S_comfort=mean("comfort_score"),
                    attempts=len(self.rows), invalid_attempts=len(self.rows) - n,
                    collisions=sum(bool(r.get("collision")) for r in valid),
                    safe_completed=sum(bool(r.get("completed")) and not r.get("collision") for r in valid),
                    unwarned_safe_passages=sum(bool(r.get("completed")) and not r.get("collision")
                                              and not r.get("warned") for r in valid),
                    target=self.target, target_reached=n >= self.target,
                    baseline_passed_ids=passed,
                    baseline_accepted=self.mode == "baseline" and len(passed) == self.target and n == self.target)


def read_vehicle(vid, now):
    speed = traci.vehicle.getSpeed(vid)
    angle = math.radians(90.0 - traci.vehicle.getAngle(vid))
    velocity = (speed * math.cos(angle), speed * math.sin(angle))
    return dict(time=now, veh_id=vid, pos=tuple(traci.vehicle.getPosition(vid)), velocity=velocity,
                heading=(math.cos(angle), math.sin(angle)),
                speed=speed, lane_id=traci.vehicle.getLaneID(vid), lane_pos=traci.vehicle.getLanePosition(vid),
                road=traci.vehicle.getRoadID(vid), length=traci.vehicle.getLength(vid),
                width=traci.vehicle.getWidth(vid), type_id=traci.vehicle.getTypeID(vid))


class VehicleAssessment:
    def __init__(self, event, role):
        self.event, self.role = event, role
        self.vid = event[role + "_id"]
        self.reference_speed = event[role + "_speed"]
        ideal = ((event[role + "_margin"] + event[role + "_internal_length"] +
                  event[role + "_length"] + event["clear_distance_m"]) / self.reference_speed
                 + event["hold_time_s"])
        self.cfg = replace(CompositeScoreConfig(), t_ideal=ideal, t_max=ideal + 3.0,
                           use_vehicle_specific_mass=False, csv_path="")
        self.model = ScoreModel(self.cfg)
        self.release_time = None
        self.latest = None
        self.completion_candidate = None
        self.completion_time = None
        self.completion_speed = None
        self.collision = False
        self.max_delta_v = self.max_penetration = self.max_energy = 0.0
        self.type_id = None

    def observe(self, data):
        self.latest = data
        self.type_id = data.get("type_id", self.type_id)
        if self.release_time is None or data["time"] <= self.release_time:
            return
        sample = VehicleSample(data["time"], self.vid, data["pos"], data["velocity"],
                               data["speed"], data["lane_id"], data["lane_pos"],
                               traffic_avg_speed=self.reference_speed)
        self.model.push(sample)
        stable = (abs(sample.accel_long) <= self.cfg.stable_accel_abs_max and
                  abs(sample.accel_lat) <= self.cfg.a_lat_max and
                  abs(sample.jerk) <= self.cfg.stable_jerk_abs_max)
        clear = (data["road"] == self.event[self.role + "_outgoing"] and
                 data["lane_pos"] >= self.event["clear_distance_m"] + data["length"])
        if self.completion_time is None and not self.collision:
            if clear and stable:
                if self.completion_candidate is None:
                    self.completion_candidate = data["time"]
                elif data["time"] - self.completion_candidate >= self.event["hold_time_s"] - 1e-8:
                    self.completion_time = data["time"]
                    self.completion_speed = data["speed"]
            else:
                self.completion_candidate = None

    def mark_collision(self, own, other, collision, own_is_collider, previous_other=None):
        self.collision = True
        if own is None or other is None:
            return
        def center(data):
            norm = math.hypot(*data["velocity"])
            unit = data.get("heading") or ((data["velocity"][0] / norm, data["velocity"][1] / norm)
                                           if norm > 1e-6 else (1.0, 0.0))
            return (data["pos"][0] - 0.5 * data["length"] * unit[0],
                    data["pos"][1] - 0.5 * data["length"] * unit[1])
        a, b = center(own), center(other)
        dx, dy = a[0] - b[0], a[1] - b[1]
        distance = math.hypot(dx, dy)
        nx, ny = (dx / distance, dy / distance) if distance > 1e-6 else (1.0, 0.0)
        # 用进入接触前的相对位置确定法向，避免穿越中心后方向反转。
        if self.latest is not None:
            before_a, before_b = center(self.latest), center(previous_other or other)
            bx, by = before_a[0] - before_b[0], before_a[1] - before_b[1]
            before_distance = math.hypot(bx, by)
            if before_distance > 1e-6:
                nx, ny = bx / before_distance, by / before_distance
        def impact_velocity(data, field):
            reported = getattr(collision, field, None)
            if reported is None:
                return data["velocity"]
            heading = data.get("heading")
            if heading is None:
                norm = math.hypot(*data["velocity"])
                heading = (data["velocity"][0] / norm, data["velocity"][1] / norm) if norm > 1e-6 else (1.0, 0.0)
            return (float(reported) * heading[0], float(reported) * heading[1])
        va = impact_velocity(own, "colliderSpeed" if own_is_collider else "victimSpeed")
        vb = impact_velocity(other, "victimSpeed" if own_is_collider else "colliderSpeed")
        relative = max(0.0, -((va[0] - vb[0]) * nx + (va[1] - vb[1]) * ny))
        mass_a, mass_b = self.cfg.ego_mass_kg, self.cfg.other_mass_kg
        mass_sum = max(1e-6, mass_a + mass_b)
        self.max_delta_v = max(self.max_delta_v,
                               (1 + self.cfg.restitution_e) * mass_b / mass_sum * relative)
        radius = lambda d: 0.5 * math.hypot(d["length"], d["width"])
        self.max_penetration = max(self.max_penetration, radius(own) + radius(other) - distance, 0.0)
        self.max_energy = max(self.max_energy, 0.5 * (mass_a * mass_b / mass_sum) * relative * relative)

    def result(self, end_time):
        samples = self.model.active["samples"]
        ep = dict(collision=self.collision, max_delta_v=self.max_delta_v,
                  max_penetration_m=self.max_penetration, max_collision_energy_j=self.max_energy,
                  start_time=self.release_time or end_time, completion_time=self.completion_time,
                  completion_speed=self.completion_speed,
                  traffic_avg_speed_at_completion=self.reference_speed)
        safety = self.model._calc_safety(ep) if samples else 0.0
        s_time, s_speed, performance = self.model._calc_performance(ep)
        s_lat, s_jerk, comfort = self.model._calc_comfort(samples)
        return dict(veh_id=self.vid, role=self.role, samples=len(samples), collision=self.collision,
                    type_id=self.type_id, planned_type_id=self.event.get(self.role + "_type_id"),
                    driving_class=driving_class(self.type_id),
                    completed=self.completion_time is not None, completion_time=self.completion_time,
                    release_time=self.release_time, completion_speed=self.completion_speed,
                    reference_speed=self.reference_speed, t_ideal=self.cfg.t_ideal, t_max=self.cfg.t_max,
                    safety_score=safety, performance_score=performance, comfort_score=comfort,
                    total_score=self.model._weighted_sum(safety, performance, comfort) if samples else 0.0,
                    s_time=s_time, s_speed=s_speed, s_lat=s_lat, s_jerk=s_jerk,
                    max_abs_lat_accel=max((abs(s.accel_lat) for s in samples), default=0.0),
                    max_abs_jerk=max((abs(s.jerk) for s in samples), default=0.0),
                    max_delta_v=self.max_delta_v, max_penetration_m=self.max_penetration,
                    max_collision_energy_j=self.max_energy)


class ConflictEvent:
    def __init__(self, spec, mode):
        self.spec, self.mode = spec, mode
        pair_fields = {key: spec[key] for key in original.RiskPair.__dataclass_fields__ if key in spec}
        self.helper = original.PairController(original.RiskPair(**pair_fields))
        self.vehicles = {spec[r + "_id"]: VehicleAssessment(spec, r) for r in ("left", "through")}
        self.stage_time = None
        self.failed_deployment = False
        self.pair_collision = False
        self.collision_time = None
        self.warning_times = {}
        self.finished = False
        self.collision_rows = []

    def drive(self, now, ids, red):
        e = self.spec
        if self.failed_deployment:
            return
        if self.stage_time is None:
            if not set(self.vehicles).issubset(ids):
                return
            if set(self.vehicles) & red.sumo_controlled:
                self.failed_deployment = True
                self.stage_time = now
                logging.warning("[DEPLOYMENT] event=%d 存在部署前干预，保留控制并标记无效", e["event_id"])
                return
            for role in ("left", "through"):
                self.helper._prepare_vehicle(e[role + "_id"], e[role + "_lane"], e[role + "_margin"])
            self.stage_time = now
            return
        for vid, assessment in self.vehicles.items():
            role = assessment.role
            planned = self.stage_time + e["release_delay"] + e[role + "_offset"]
            if now + 1e-8 < planned or vid not in ids:
                continue
            if assessment.release_time is None:
                assessment.release_time = now
            # 预警后由干预控制器接管，禁止注入再次覆盖制动或恢复通行。
            if vid not in red.sumo_controlled:
                self.helper._release_vehicle(vid, e[role + "_speed"])

    def observe(self, now, ids, collisions, red):
        snapshots = {}
        for vid, assessment in self.vehicles.items():
            if vid in ids:
                snapshots[vid] = read_vehicle(vid, now)
            if self.mode == "joint" and vid in red.sumo_controlled and vid not in self.warning_times:
                self.warning_times[vid] = now
        for c in collisions:
            a = getattr(c, "collider", None)
            b = getattr(c, "victim", None) or getattr(c, "collidee", None)
            if not ({a, b} & set(self.vehicles)):
                continue
            self.pair_collision |= {a, b} == set(self.vehicles)
            self.collision_time = now if self.collision_time is None else self.collision_time
            for vid, other in ((a, b), (b, a)):
                if vid in self.vehicles:
                    if other not in snapshots and other in ids:
                        snapshots[other] = read_vehicle(other, now)
                    previous_other = self.vehicles[other].latest if other in self.vehicles else None
                    self.vehicles[vid].mark_collision(snapshots.get(vid), snapshots.get(other), c, vid == a,
                                                      previous_other=previous_other)
            self.collision_rows.append(dict(event_id=self.spec["event_id"], time=now, collider=a, victim=b,
                                            x=snapshots.get(a, {}).get("pos", (None, None))[0],
                                            y=snapshots.get(a, {}).get("pos", (None, None))[1]))
        for vid, assessment in self.vehicles.items():
            if vid in snapshots:
                assessment.observe(snapshots[vid])
        return snapshots

    def is_due(self, now):
        start = self.stage_time if self.stage_time is not None else self.spec["stage_time"]
        return now >= start + self.spec["release_delay"] + 0.1 + self.spec["observation_s"] - 1e-8

    def finish(self, now, full_window=True):
        cars = [v.result(now) for v in self.vehicles.values()]
        deployed = all(v.release_time is not None for v in self.vehicles.values())
        sampled = all(c["samples"] >= 3 for c in cars)
        collision = any(c["collision"] for c in cars)
        completed = all(c["completed"] for c in cars)
        timely = any(
            (self.collision_time is None or t < self.collision_time)
            and (self.vehicles[vid].completion_time is None or t < self.vehicles[vid].completion_time)
            for vid, t in self.warning_times.items()
        )
        classified = classify_outcome(full_window and deployed and sampled, timely, completed, collision)
        mean = lambda key: sum(c[key] for c in cars) / 2
        row = dict(event_id=self.spec["event_id"], name=self.spec["name"], end_time=now,
                   left_type_id=cars[0]["type_id"], through_type_id=cars[1]["type_id"],
                   left_driving_class=cars[0]["driving_class"], through_driving_class=cars[1]["driving_class"],
                   valid=classified["valid"], success=classified["success"] if self.mode == "joint" else False,
                   collision=collision, pair_collision=self.pair_collision,
                   collision_time=self.collision_time, completed=completed, warned=bool(self.warning_times),
                   timely_intervention=timely, warning_times=self.warning_times,
                   total_score=mean("total_score"), safety_score=mean("safety_score"),
                   performance_score=mean("performance_score"), comfort_score=mean("comfort_score"),
                   min_vehicle_safety=min(c["safety_score"] for c in cars),
                   reason="observed" if classified["valid"] else
                   "incomplete_window" if not full_window else
                   "pre_stage_intervention" if self.failed_deployment else "deployment_or_sampling_failed")
        self.finished = True
        return row, cars


def _append(path, rows):
    if not rows:
        return
    exists = path.exists()
    with path.open("a" if exists else "x", newline="", encoding="utf-8" if exists else "utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        if not exists:
            writer.writeheader()
        writer.writerows(rows)


def verify_baseline(report_path, manifest):
    report = json.loads(Path(report_path).read_text(encoding="utf-8"))
    expected_ids = {e["event_id"] for e in manifest["events"]}
    if (report.get("mode") != "baseline" or report.get("manifest_id") != manifest["manifest_id"]
            or not report.get("baseline_accepted")
            or set(report.get("baseline_passed_ids", [])) != expected_ids
            or report.get("input_hashes") != manifest["input_hashes"]):
        raise ValueError("基线报告未证明本清单所有目标对均实际碰撞，不能作为已验收的成对实验")
    if manifest.get("penetration") and (
            report.get("penetration") != manifest["penetration"] or
            report.get("runtime_type_validation", {}).get("status") != "matched_observed"):
        raise ValueError("基线报告的渗透率或实际车型核验不符")
    return report


def run(args):
    brake_decel = getattr(args, "brake_decel", 6.0)
    if not math.isfinite(brake_decel) or brake_decel <= 0:
        raise ValueError("--brake-decel 必须是有限正数，单位为 m/s^2")
    manifest = load_manifest(args.source / "scene12_events.json")
    for name, value in dict(manifest["asset_hashes"], **manifest["input_hashes"]).items():
        if sha256(args.source / name) != value:
            raise ValueError("当前实验输入与事件清单不一致: " + name)
    verified = False
    if args.mode == "joint":
        if args.baseline_report:
            verify_baseline(args.baseline_report, manifest)
            verified = True
        elif not args.allow_unverified_baseline:
            raise ValueError("联合评估请提供 --baseline-report；探索运行可显式加 --allow-unverified-baseline")
    folder = args.output / manifest["manifest_id"][:12] / (
        args.mode + "_" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    folder.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s", force=True,
                        handlers=[logging.FileHandler(str(folder / "evaluation.log"), encoding="utf-8"),
                                  logging.StreamHandler()])
    (folder / "scene12_events.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    ledger = EventLedger(manifest["event_target"], args.mode)
    events = [ConflictEvent(e, args.mode) for e in manifest["events"]]
    red = (WarningBrakeController(manifest["events"], traci, decel=brake_decel,
                                  paths=load_braking_paths(args.source / "road.net.xml", manifest["events"]))
           if args.mode == "joint" else
           original.RedInterveneController({vid for e in events for vid in e.vehicles}))
    types = TypeMonitor(manifest.get("vehicle_type_assignments"))
    status, termination, now, simulation = "connecting", None, 0.0, None

    def save():
        report = ledger.summary()
        report.update(status=status, termination_reason=termination, simulation_time=now,
                      manifest_id=manifest["manifest_id"], seed=manifest["seed"],
                      input_hashes=manifest["input_hashes"], asset_hashes=manifest["asset_hashes"],
                      baseline_verified=verified, provisional=args.mode == "joint" and not verified,
                      source=str(args.source.resolve()), port=args.port,
                      client_order=args.client_order or (1 if args.mode == "baseline" else 2),
                      scoring_config=asdict(replace(CompositeScoreConfig(), use_vehicle_specific_mass=False)),
                      sampling_notes="Pair mean; geometry-derived time baseline; planned per-movement reference speed; warmup jerk; approximate equal-mass collision severity")
        report.update(penetration=manifest.get("penetration"), traffic_penetration=types.summary(),
                      runtime_type_validation=types.validation())
        report["intervention_config"] = (red.configuration() if args.mode == "joint" else
                                         dict(policy="baseline_no_red_response"))
        if args.mode == "joint":
            report["intervention_actions"] = dict(red.counts)
        if types.mismatches:
            report["baseline_accepted"] = False
            report["baseline_verified"] = False
            report["provisional"] = args.mode == "joint"
        (folder / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        return report

    def record(event, full=True):
        row, cars = event.finish(now, full)
        if ledger.add(row):
            _append(folder / "events.csv", [row])
            _append(folder / "vehicles.csv", [dict(event_id=row["event_id"], **c) for c in cars])
            _append(folder / "collisions.csv", event.collision_rows)
            logging.info("[EVENT] id=%d valid=%s success=%s collision=%s N=%d/%d S=%.6f",
                         row["event_id"], row["valid"], row["success"], row["collision"],
                         ledger.summary()["N"], ledger.target, row["total_score"])

    save()
    logging.info("只连接人工启动的服务；mode=%s port=%s output=%s", args.mode, args.port, folder)
    try:
        simulation = original.ExternalSumoClient(args.host, args.port,
                     args.client_order or (1 if args.mode == "baseline" else 2), args.retries, 1.0)
        if not simulation.connected:
            status = "connection_failed"
            return 1
        status = "running"
        while simulation.connected:
            now = traci.simulation.getTime()
            if now >= manifest["end_time"] - 1e-8:
                break
            ids = set(traci.vehicle.getIDList())
            observed_types = {}
            for vid in ids:
                try:
                    observed_types[vid] = traci.vehicle.getTypeID(vid)
                except traci.TraCIException:
                    continue
            types.observe(observed_types)
            collisions = traci.simulation.getCollisions()
            if args.mode == "joint":
                red.apply(now)
            for event in events:
                if event.finished or ledger.summary()["target_reached"] or now < event.spec["stage_time"]:
                    continue
                # 先在当前物理状态采样，再执行准备/释放等命令，排除 moveTo 瞬移差分。
                if event.stage_time is not None:
                    snapshots = event.observe(now, ids, collisions, red)
                    _append(folder / "trajectory.csv", [dict(event_id=event.spec["event_id"], **data)
                                                        for vid, data in snapshots.items() if vid in event.vehicles])
                event.drive(now, ids, red)
                if event.is_due(now):
                    record(event)
                    if args.mode == "joint":
                        red.finish_event(event.spec["event_id"], now)
                    else:
                        for vid in event.vehicles:
                            if vid in ids and vid not in red.sumo_controlled:
                                red._return_to_sumo_control(vid, now)
                    if ledger.summary()["target_reached"]:
                        status = "target_reached"
                        logging.info("[SUMMARY] %s", json.dumps(save(), ensure_ascii=False))
                        if args.stop_after_target:
                            break
                    else:
                        save()
            if args.mode == "joint":
                _append(folder / "interventions.csv", red.drain_actions())
            if args.stop_after_target and ledger.summary()["target_reached"]:
                break
            if not simulation.tick():
                termination = "traci_step_failed"
                break
        status = "target_reached" if ledger.summary()["target_reached"] else "ended_before_target"
    except KeyboardInterrupt:
        termination = "user_interrupt"
        status = "target_reached" if ledger.summary()["target_reached"] else "interrupted_before_target"
    except RuntimeTypeMismatch:
        termination = "runtime_vehicle_type_mismatch"
        status = "input_mismatch"
        logging.exception("运行车辆类型与案例分配不符；请先应用案例，再重新启动仿真")
    except Exception:
        termination = "exception"
        status = "target_reached" if ledger.summary()["target_reached"] else "error"
        logging.exception("评估异常，保存已有数据")
    finally:
        try:
            if args.mode == "joint":
                _append(folder / "interventions.csv", red.drain_actions())
            for event in events:
                if not event.finished and event.stage_time is not None:
                    record(event, full=False)
            report = save()
            logging.info("最终状态=%s N=%d/%d R=%s 基线验收=%s 输出=%s", status, report["N"],
                         ledger.target, report["R"], report["baseline_accepted"], folder)
        finally:
            if simulation is not None:
                simulation.close()
    final = ledger.summary()
    if types.mismatches:
        return 4
    if not final["target_reached"]:
        return 2
    if args.mode == "baseline" and not final["baseline_accepted"]:
        return 3
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("baseline", "joint"), default="joint")
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=64625, help="本次人工启动的实际 SUMO TraCI 端口")
    parser.add_argument("--client-order", type=int)
    parser.add_argument("--retries", type=int, default=10)
    parser.add_argument("--baseline-report", type=Path)
    parser.add_argument("--allow-unverified-baseline", action="store_true")
    parser.add_argument("--stop-after-target", action="store_true")
    def positive_deceleration(value):
        try:
            number = float(value)
        except ValueError:
            raise argparse.ArgumentTypeError("减速度必须是有限正数，单位为 m/s^2")
        if not math.isfinite(number) or number <= 0:
            raise argparse.ArgumentTypeError("减速度必须是有限正数，单位为 m/s^2")
        return number
    parser.add_argument("--brake-decel", type=positive_deceleration, default=6.0,
                        help="joint 模式红色预警后的目标制动减速度，默认 6.0 m/s^2")
    parser.add_argument("--output", type=Path, default=RESULT_ROOT)
    args = parser.parse_args(argv)
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
