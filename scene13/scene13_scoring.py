# -*- coding: utf-8 -*-
"""Frozen scene5 scoring formulas and scene13 event statistics; stdlib only.

No runtime dependency on scene5/scene12 or any simulator. ScoreModel's seven
formula methods are checked against the scene5 reference using AST extraction.
Collision metrics are model estimates, never measured injury or contact forces.
"""
import math
from dataclasses import dataclass, replace
from typing import Any, Dict, List, Optional, Tuple

@dataclass
class CompositeScoreConfig:
    """综合评分参数。

    与 PDF 中公式保持一致并对轻微碰撞 q 进行动态化：
    - 安全性：无碰撞=1；轻微碰撞=q_dyn；严重碰撞=0。
    - 高效性：S_performance = alpha * S_time + (1 - alpha) * S_speed。
    - 舒适性：S_comfort = beta * S_lat + (1 - beta) * S_jerk。

    说明：PDF 原文公式(2-19)将 S_safety <= q 的回合总分置 0；
    这里根据当前讨论修正为：q_dyn 作为安全性中间分参与加权，
    任务可靠度模块单独把“发生碰撞”记为任务失败。

    动态 q 思路：
    - q_minor_collision 是轻微碰撞的最高安全分上限；
    - q_minor_collision_min 是轻微碰撞的最低安全分下限；
    - q_dyn 根据 Delta-v、碰撞侵入深度、碰撞能量共同下降。
    """
    # 综合评分权重 w1~w3。经验值，可后续替换。
    w_safety: float = 0.4
    w_performance: float = 0.35
    w_comfort: float = 0.25

    # 效率评分权重 alpha。经验值，可后续替换。
    alpha_time: float = 0.5

    # 舒适性评分权重 beta。经验值，可后续替换。
    beta_lat: float = 0.5

    # q: 轻微碰撞安全分上限。发生轻微碰撞时，实际使用动态 q_dyn <= q_minor_collision。
    q_minor_collision: float = 0.5
    # q_dyn 下限。若碰撞虽未超过 Delta-v 严重阈值，但侵入深度/能量很大，可下降到该下限。
    q_minor_collision_min: float = 0.0

    # PDF: Delta v_thr = 15.65 km/h。内部统一使用 m/s。
    delta_v_thr_kmh: float = 15.65

    # 车辆参数。SUMO 默认/常见乘用车经验值，可按车型替换。
    ego_mass_kg: float = 1500.0
    other_mass_kg: float = 1500.0
    restitution_e: float = 0.1
    default_vehicle_radius_m: float = 2.5
    use_vehicle_specific_mass: bool = True

    # 动态 q 严重度参数。
    # penetration_thr_m: 碰撞侵入深度归一化阈值；
    # collision_energy_thr_j: 碰撞能量归一化阈值；
    # 三个 severity_weight_* 建议相加为 1，代码内部会自动归一化。
    penetration_thr_m: float = 1.0
    collision_energy_thr_j: float = 25000.0
    severity_weight_delta_v: float = 0.5
    severity_weight_penetration: float = 0.3
    severity_weight_energy: float = 0.2

    # 任务完成时间参数。经验值，可按场景替换。
    t_ideal: float = 3.0
    t_max: float = 6.0

    # 速度协调性参数。经验值，可按道路限速/交通流分布替换。
    delta_v_max: float = 10.0
    traffic_avg_radius_m: float = 80.0

    # 舒适性参数。A_lat_ideal=0.315、A_lat_max=2、jerk_max=15 来自 PDF；
    # jerk_ideal 为场景理想值，PDF 未给定，先用经验值 2 m/s^3。
    a_lat_ideal: float = 0.315
    a_lat_max: float = 2.0
    jerk_ideal: float = 2.0
    jerk_max: float = 15.0

    # 任务完成判定参数。经验值，可按场景/风险事件类型替换。
    task_hold_time: float = 1.0
    safe_distance_m: float = 15.0
    safe_ttc_s: float = 4.0
    completion_speed_threshold_mps: float = 8.0
    stable_accel_abs_max: float = 3.0
    stable_jerk_abs_max: float = 10.0
    score_only_effective_risk: bool = True

    # 结果输出文件。
    csv_path: str = ""

    @property
    def delta_v_thr(self) -> float:
        return self.delta_v_thr_kmh / 3.6

@dataclass
class VehicleSample:
    time: float
    veh_id: str
    pos: Tuple[float, float]
    velocity: Tuple[float, float]
    speed: float
    lane_id: str
    lane_pos: float
    accel_vec: Tuple[float, float] = (0.0, 0.0)
    accel_long: float = 0.0
    accel_lat: float = 0.0
    jerk: float = 0.0
    traffic_avg_speed: Optional[float] = None

class ScoreModel:
    def __init__(self, config=None):
        self.cfg = config or CompositeScoreConfig()
        self.active = {"samples": []}

    def push(self, sample):
        if self.active["samples"] and sample.time <= self.active["samples"][-1].time:
            return
        self._update_accel_and_jerk(sample)
        self.active["samples"].append(sample)

    @staticmethod
    def _clip01(x: float) -> float:
        return max(0.0, min(1.0, float(x)))

    def _weighted_sum(self, s_safety: float, s_performance: float, s_comfort: float) -> float:
        w_sum = self.cfg.w_safety + self.cfg.w_performance + self.cfg.w_comfort
        if w_sum <= 0:
            return 0.0
        return self._clip01(
            (self.cfg.w_safety * s_safety +
             self.cfg.w_performance * s_performance +
             self.cfg.w_comfort * s_comfort) / w_sum
        )

    def _calc_safety(self, ep: Dict[str, Any]) -> float:
        """安全性评分：无碰撞=1；严重碰撞=0；轻微碰撞=q_dyn。

        与固定 q 版本相比，q_dyn 不再是常数，而是由三个归一化严重度共同决定：
        1) Delta-v：碰撞导致的速度变化量；
        2) penetration：由车辆中心距离和等效半径估计的侵入深度；
        3) energy：基于约化质量和法向相对速度估计的碰撞能量。
        """
        if not ep["collision"]:
            return 1.0
        if ep["max_delta_v"] > self.cfg.delta_v_thr:
            return 0.0
        return self._calc_dynamic_q(ep)

    def _calc_dynamic_q(self, ep: Dict[str, Any]) -> float:
        q_max = self._clip01(self.cfg.q_minor_collision)
        q_min = self._clip01(self.cfg.q_minor_collision_min)
        if q_min > q_max:
            q_min = q_max

        dv_norm = self._clip01(ep.get("max_delta_v", 0.0) / max(1e-6, self.cfg.delta_v_thr))
        penetration_norm = self._clip01(
            ep.get("max_penetration_m", 0.0) / max(1e-6, self.cfg.penetration_thr_m)
        )
        energy_norm = self._clip01(
            ep.get("max_collision_energy_j", 0.0) / max(1e-6, self.cfg.collision_energy_thr_j)
        )

        w_dv = max(0.0, self.cfg.severity_weight_delta_v)
        w_pen = max(0.0, self.cfg.severity_weight_penetration)
        w_energy = max(0.0, self.cfg.severity_weight_energy)
        w_sum = w_dv + w_pen + w_energy
        if w_sum <= 1e-9:
            severity = dv_norm
        else:
            severity = (
                w_dv * dv_norm +
                w_pen * penetration_norm +
                w_energy * energy_norm
            ) / w_sum
        severity = self._clip01(severity)

        # 严重度越高，q_dyn 越低；当严重度为 0 时，q_dyn=q_max；严重度为 1 时，q_dyn=q_min。
        return self._clip01(q_max - (q_max - q_min) * severity)

    def _calc_performance(self, ep: Dict[str, Any]) -> Tuple[float, float, float]:
        if ep["completion_time"] is None:
            return 0.0, 0.0, 0.0
        task_time = max(0.0, ep["completion_time"] - ep["start_time"])
        if task_time <= self.cfg.t_ideal:
            s_time = 1.0
        else:
            denom = max(1e-6, self.cfg.t_max - self.cfg.t_ideal)
            s_time = max(0.0, 1.0 - (task_time - self.cfg.t_ideal) / denom)

        v = ep["completion_speed"]
        v_traffic = ep["traffic_avg_speed_at_completion"]
        if v is None or v_traffic is None:
            s_speed = 0.0
        else:
            diff = abs(v - v_traffic)
            if diff > self.cfg.delta_v_max:
                s_speed = 0.0
            else:
                s_speed = 1.0 - diff / max(1e-6, self.cfg.delta_v_max)

        performance = self._clip01(self.cfg.alpha_time * s_time + (1.0 - self.cfg.alpha_time) * s_speed)
        return self._clip01(s_time), self._clip01(s_speed), performance

    def _calc_comfort(self, samples: List[VehicleSample]) -> Tuple[float, float, float]:
        max_abs_lat = max(abs(x.accel_lat) for x in samples) if samples else 0.0
        max_abs_jerk = max(abs(x.jerk) for x in samples) if samples else 0.0

        if max_abs_lat <= self.cfg.a_lat_ideal:
            s_lat = 1.0
        else:
            denom = max(1e-6, self.cfg.a_lat_max - self.cfg.a_lat_ideal)
            s_lat = max(0.0, 1.0 - (max_abs_lat - self.cfg.a_lat_ideal) / denom)

        if max_abs_jerk <= self.cfg.jerk_ideal:
            s_jerk = 1.0
        else:
            denom = max(1e-6, self.cfg.jerk_max - self.cfg.jerk_ideal)
            s_jerk = max(0.0, 1.0 - (max_abs_jerk - self.cfg.jerk_ideal) / denom)

        comfort = self._clip01(self.cfg.beta_lat * s_lat + (1.0 - self.cfg.beta_lat) * s_jerk)
        return self._clip01(s_lat), self._clip01(s_jerk), comfort

    def _update_accel_and_jerk(self, sample: VehicleSample):
        samples: List[VehicleSample] = self.active["samples"] if self.active else []
        if not samples:
            return
        prev = samples[-1]
        dt = max(1e-6, sample.time - prev.time)
        ax = (sample.velocity[0] - prev.velocity[0]) / dt
        ay = (sample.velocity[1] - prev.velocity[1]) / dt
        sample.accel_vec = (ax, ay)

        speed_norm = math.hypot(sample.velocity[0], sample.velocity[1])
        if speed_norm > 1e-6:
            tx, ty = sample.velocity[0] / speed_norm, sample.velocity[1] / speed_norm
        else:
            prev_norm = math.hypot(prev.velocity[0], prev.velocity[1])
            if prev_norm > 1e-6:
                tx, ty = prev.velocity[0] / prev_norm, prev.velocity[1] / prev_norm
            else:
                tx, ty = 1.0, 0.0
        nx, ny = -ty, tx
        sample.accel_long = ax * tx + ay * ty
        sample.accel_lat = ax * nx + ay * ny

        jx = (sample.accel_vec[0] - prev.accel_vec[0]) / dt
        jy = (sample.accel_vec[1] - prev.accel_vec[1]) / dt
        sample.jerk = math.hypot(jx, jy)


def classify_outcome(deployed, complete_window, collision, lost=False,
                     teleported=False, evidence=True):
    """Risk validity is independent of warnings, movement and bridge completion.

    Evidence can come from this event's physical TTC/collision or a matched
    baseline. A deployed, evidenced loss stays in the reliability denominator.
    An incomplete observation can never establish avoidance success.
    """
    valid = bool(deployed and evidence)
    if not deployed:
        reason = "not_deployed"
    elif not evidence:
        reason = "risk_evidence_missing"
    elif collision:
        reason = "collision"
    elif teleported:
        reason = "teleported"
    elif lost:
        reason = "lost"
    elif not complete_window:
        reason = "incomplete_window"
    else:
        reason = "collision_free_window"
    return dict(valid=valid, success=bool(valid and complete_window and not
                (collision or lost or teleported)), reason=reason)


def _finite_score(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


class EventLedger:
    """Count every valid attempt, including all observed failures.

    Each mean explicitly reports its own participating count. Missing scores
    are excluded as missing, never silently converted to zero or full credit.
    Twenty valid events alone are insufficient for a complete formal report:
    all twenty windows and all twenty complete score records are also needed.
    """
    SCORE_KEYS = ("total_score", "safety_score", "performance_score", "comfort_score")

    def __init__(self, target=20, mode="joint"):
        if not isinstance(target, int) or isinstance(target, bool) or target < 1:
            raise ValueError("target must be a positive integer")
        if mode not in ("joint", "baseline"):
            raise ValueError("mode must be joint or baseline")
        self.target, self.mode, self.rows = target, mode, []

    def add(self, row):
        if any(r["event_id"] == row["event_id"] for r in self.rows):
            raise ValueError("duplicate event_id")
        record = dict(row)
        if "deployed" in record:
            record.update(classify_outcome(
                record["deployed"], record.get("complete_window", False),
                record.get("collision", False), record.get("lost", False),
                record.get("teleported", False), record.get("evidence", False)))
        else:
            # Explicit classified rows are accepted, while still enforcing the
            # physical failure and full-window conditions on any success flag.
            record["success"] = bool(record.get("valid") and record.get("success")
                and record.get("complete_window") and not record.get("collision")
                and not record.get("lost") and not record.get("teleported"))
        self.rows.append(record)
        return True

    def summary(self):
        valid = [r for r in self.rows if r.get("valid")]
        n = len(valid)
        ns = sum(bool(r.get("success")) for r in valid)
        n_windows = sum(bool(r.get("complete_window")) for r in valid)
        n_scored = sum(all(_finite_score(r.get(k)) for k in self.SCORE_KEYS) for r in valid)
        counts, means = {}, {}
        for key in self.SCORE_KEYS:
            values = [r[key] for r in valid if _finite_score(r.get(key))]
            counts[key] = len(values)
            means[key] = sum(values) / len(values) if values else None
        completed = sum(bool(r.get("completed")) for r in valid)
        warned = sum(bool(r.get("warned")) for r in valid)
        delays = [r['intervention_delay'] for r in valid if r.get('warned')
                  and isinstance(r.get('intervention_delay'),(int,float))
                  and math.isfinite(r['intervention_delay'])]
        passed = [r["event_id"] for r in valid if r.get("evidence")]
        collision_ids = [r["event_id"] for r in valid if r.get("pair_collision")]
        target_reached = n >= self.target
        complete = bool(self.target == 20 and target_reached and
                        n_windows >= self.target and n_scored >= self.target)
        return dict(mode=self.mode, N=n, Ns=ns, R=ns / n if n else None,
                    N_scored=n_scored, N_complete_window=n_windows,
                    S=means["total_score"], S_safety=means["safety_score"],
                    S_performance=means["performance_score"], S_comfort=means["comfort_score"],
                    score_means=means, score_sample_counts=counts,
                    attempts=len(self.rows), invalid_attempts=len(self.rows) - n,
                    injection_commands=sum(bool(r.get('injection_command_accepted')) for r in self.rows),
                    confirmed_merges=sum(bool(r.get('merge_confirmed')) for r in self.rows),
                    collisions=sum(bool(r.get("collision")) for r in valid),
                    lost=sum(bool(r.get("lost")) for r in valid),
                    teleported=sum(bool(r.get("teleported")) for r in valid),
                    completed=completed, completion_rate=completed / n if n else None,
                    warned_events=warned,warning_rate=warned/n if n else None,
                    intervention_delay_mean_s=sum(delays)/len(delays) if delays else None,
                    intervention_delay_samples=len(delays),
                    safe_completed=sum(bool(r.get("completed")) and not r.get("collision")
                                       for r in valid),
                    unwarned_safe_passages=sum(bool(r.get("completed")) and not r.get("collision")
                                              and not r.get("warned") for r in valid),
                    target=self.target, target_reached=target_reached, complete=complete,
                    status="complete" if complete else "partial",
                    baseline_passed_ids=passed,
                    baseline_collision_ids=collision_ids,
                    baseline_accepted=bool(self.mode == "baseline" and
                                           len(passed) >= self.target and n_windows >= self.target))


class VehicleAssessment:
    """Assess ego kinematics and the worst collision involving the event pair.

    start(t0) fixes the injection clock. observe accepts front-bumper positions
    as supplied by SUMO. A completion requires the ego tail beyond the bridge
    exit by one metre, followed by one second of stable motion. Speed references
    carry provenance; absent traffic observations use the manifest speed limit.
    """
    def __init__(self, event, config=None):
        if (not all(math.isfinite(float(event[key])) for key in ("t_ideal", "t_max"))
                or float(event["t_ideal"]) <= 0 or float(event["t_max"]) <= float(event["t_ideal"])):
            raise ValueError("manifest requires 0 < t_ideal < t_max")
        self.event = dict(event)
        self.vid = event["ego_id"]
        self.cfg = replace(config or CompositeScoreConfig(),
                           t_ideal=float(event["t_ideal"]), t_max=float(event["t_max"]))
        self.model = ScoreModel(self.cfg)
        self.release_time = None
        self.latest = None
        self.completion_candidate = None
        self.completion_time = None
        self.completion_speed = None
        self.completion_reference_speed = None
        self.completion_reference_source = None
        self.collision = False
        self.max_delta_v = self.max_penetration = self.max_energy = 0.0
        self.collision_records = []
        self.collision_metrics_complete = True
        self.type_id = None
        self.traffic_observed_samples = 0
        self.speed_limit_fallback_samples = 0

    def start(self, time):
        time = float(time)
        if not math.isfinite(time):
            raise ValueError("start time must be finite")
        if self.release_time is not None:
            if time != self.release_time:
                raise ValueError("injection time is fixed once started")
            return
        self.release_time = time

    def observe(self, data):
        if data["veh_id"] != self.vid:
            return
        values = [data["time"], data["speed"], data["lane_pos"], data["length"], data["width"]]
        values.extend(data["pos"])
        values.extend(data["velocity"])
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("vehicle observations must contain finite kinematics")
        if data["length"] <= 0 or data["width"] <= 0 or data["speed"] < 0:
            raise ValueError("vehicle dimensions must be positive and speed nonnegative")
        self.type_id = data.get("type_id", self.type_id)
        if self.release_time is None or data["time"] < self.release_time:
            self.latest = dict(data)
            return
        samples = self.model.active["samples"]
        if samples and data["time"] <= samples[-1].time:
            return
        self.latest = dict(data)
        reference = data.get("traffic_avg_speed")
        source = data.get("traffic_speed_source", data.get("reference_speed_source"))
        if reference is None:
            reference = self.event.get("speed_limit")
            source = "speed_limit_fallback" if reference is not None else "unavailable"
        elif source is None:
            source = "observed_traffic"
        if reference is not None and (not math.isfinite(float(reference)) or reference < 0):
            raise ValueError("traffic reference speed must be finite and nonnegative")
        sample = VehicleSample(float(data["time"]), self.vid, tuple(data["pos"]),
                               tuple(data["velocity"]), float(data["speed"]),
                               data["lane_id"], float(data["lane_pos"]),
                               traffic_avg_speed=reference)
        self.model.push(sample)
        if source == "observed_traffic":
            self.traffic_observed_samples += 1
        elif source == "speed_limit_fallback":
            self.speed_limit_fallback_samples += 1
        stable = (len(samples) >= 3 and abs(sample.accel_long) <= self.cfg.stable_accel_abs_max
                  and abs(sample.accel_lat) <= self.cfg.a_lat_max
                  and abs(sample.jerk) <= self.cfg.stable_jerk_abs_max)
        clear = (data["road"] == self.event["exit_edge"] and
                 data["lane_pos"] > float(data["length"]) + 1.0)
        if self.completion_time is None:
            if clear and stable:
                if self.completion_candidate is None:
                    self.completion_candidate = sample.time
                elif sample.time - self.completion_candidate >= self.cfg.task_hold_time - 1e-8:
                    self.completion_time = sample.time
                    self.completion_speed = sample.speed
                    self.completion_reference_speed = reference
                    self.completion_reference_source = source
            else:
                self.completion_candidate = None

    @staticmethod
    def _heading(data):
        heading = data.get("heading")
        if heading is not None:
            norm = math.hypot(*heading)
            if norm > 1e-6:
                return heading[0] / norm, heading[1] / norm
        norm = math.hypot(*data["velocity"])
        return ((data["velocity"][0] / norm, data["velocity"][1] / norm)
                if norm > 1e-6 else (1.0, 0.0))

    @classmethod
    def _center(cls, data):
        hx, hy = cls._heading(data)
        return (data["pos"][0] - 0.5 * data["length"] * hx,
                data["pos"][1] - 0.5 * data["length"] * hy)

    def mark_collision(self, own, other, collision, own_is_collider, previous_other=None):
        """Use actual collider/victim snapshots, even for risk-car collateral hits.

        Snapshot velocity may already reflect the collision. Prefer SUMO's
        reported colliderSpeed/victimSpeed when available. Previous geometry is
        used only when the stored previous ego snapshot matches the actual own
        vehicle; collateral geometry must never borrow ego positions.
        """
        self.collision = True
        if own is None or other is None:
            self.collision_metrics_complete = False
            self.collision_records.append(dict(estimated=False, reason="missing_geometry"))
            return
        a, b = self._center(own), self._center(other)
        dx, dy = a[0] - b[0], a[1] - b[1]
        distance = math.hypot(dx, dy)
        nx, ny = (dx / distance, dy / distance) if distance > 1e-6 else (1.0, 0.0)
        if (self.latest is not None and self.latest.get("veh_id") == own.get("veh_id")
                and self.latest["time"] < own["time"] and previous_other is not None):
            pa, pb = self._center(self.latest), self._center(previous_other)
            px, py = pa[0] - pb[0], pa[1] - pb[1]
            norm = math.hypot(px, py)
            if norm > 1e-6:
                nx, ny = px / norm, py / norm

        def impact_velocity(data, field):
            value = collision.get(field) if isinstance(collision, dict) else getattr(collision, field, None)
            if value is None:
                return data["velocity"]
            hx, hy = self._heading(data)
            return float(value) * hx, float(value) * hy

        va = impact_velocity(own, "colliderSpeed" if own_is_collider else "victimSpeed")
        vb = impact_velocity(other, "victimSpeed" if own_is_collider else "colliderSpeed")
        rv = (va[0] - vb[0], va[1] - vb[1])
        relative = max(0.0, -(rv[0] * nx + rv[1] * ny)) if distance > 1e-6 else math.hypot(*rv)

        def mass(data, default):
            if self.cfg.use_vehicle_specific_mass:
                for key in ("mass_kg", "vehicleMass", "mass", "weight_kg"):
                    value = data.get(key)
                    if value is not None and math.isfinite(float(value)) and float(value) > 0:
                        return float(value)
            return default

        mass_a, mass_b = mass(own, self.cfg.ego_mass_kg), mass(other, self.cfg.other_mass_kg)
        mass_sum = max(1e-6, mass_a + mass_b)
        # Event safety covers both struck vehicles. Keep the greater modeled
        # Delta-v; for equal default masses this is the frozen scene5 formula.
        dv = (1 + self.cfg.restitution_e) * max(mass_a, mass_b) / mass_sum * relative
        radius = lambda d: 0.5 * math.hypot(d["length"], d["width"])
        penetration = max(0.0, radius(own) + radius(other) - distance)
        energy = 0.5 * (mass_a * mass_b / mass_sum) * relative * relative
        self.max_delta_v = max(self.max_delta_v, dv)
        self.max_penetration = max(self.max_penetration, penetration)
        self.max_energy = max(self.max_energy, energy)
        self.collision_records.append(dict(time=own["time"], own_id=own["veh_id"],
            other_id=other["veh_id"], estimated=True, delta_v=dv,
            penetration_m=penetration, collision_energy_j=energy,
            method="normal_impulse_equivalent_circles", relative_normal_speed=relative))

    def result(self, end_time):
        samples = self.model.active["samples"]
        started = self.release_time is not None
        ep = dict(collision=self.collision, max_delta_v=self.max_delta_v,
                  max_penetration_m=self.max_penetration, max_collision_energy_j=self.max_energy,
                  start_time=self.release_time, completion_time=self.completion_time,
                  completion_speed=self.completion_speed,
                  traffic_avg_speed_at_completion=self.completion_reference_speed)
        safety = (self.model._calc_safety(ep) if samples and
                  (not self.collision or self.collision_metrics_complete) else None)
        s_time = s_speed = performance = None
        if started and samples:
            s_time, s_speed, performance = self.model._calc_performance(ep)
        s_lat = s_jerk = comfort = None
        if len(samples) >= 3:
            s_lat, s_jerk, comfort = self.model._calc_comfort(samples)
        components = (safety, performance, comfort)
        total = self.model._weighted_sum(*components) if all(x is not None for x in components) else None
        task_time = (max(0.0, (self.completion_time if self.completion_time is not None else
                              float(end_time)) - self.release_time) if started else None)
        return dict(ego_id=self.vid, veh_id=self.vid, role="ego", samples=len(samples),
                    type_id=self.type_id, planned_type_id=self.event.get("ego_type_id"),
                    collision=self.collision, completed=self.completion_time is not None,
                    completion_time=self.completion_time, completion_speed=self.completion_speed,
                    release_time=self.release_time, task_time=task_time,
                    t_ideal=self.cfg.t_ideal, t_max=self.cfg.t_max,
                    safety_score=safety, performance_score=performance, comfort_score=comfort,
                    total_score=total, s_time=s_time, s_speed=s_speed, s_lat=s_lat, s_jerk=s_jerk,
                    score_status="scored" if total is not None else "insufficient_data",
                    reference_speed=self.completion_reference_speed if self.completion_time is not None
                                    else self.event.get("speed_limit"),
                    reference_speed_source=self.completion_reference_source if self.completion_time is not None
                                           else "speed_limit_fallback",
                    traffic_observed_samples=self.traffic_observed_samples,
                    speed_limit_fallback_samples=self.speed_limit_fallback_samples,
                    acceleration_samples=max(0, len(samples) - 1), jerk_samples=max(0, len(samples) - 2),
                    max_abs_lat_accel=max((abs(s.accel_lat) for s in samples), default=None),
                    max_abs_jerk=max((abs(s.jerk) for s in samples), default=None),
                    max_delta_v=self.max_delta_v if self.collision_metrics_complete else None,
                    max_penetration_m=self.max_penetration if self.collision_metrics_complete else None,
                    max_collision_energy_j=self.max_energy if self.collision_metrics_complete else None,
                    collision_metrics_estimated=bool(self.collision_records and self.collision_metrics_complete),
                    collision_records=list(self.collision_records),
                    formula_reference="scene5/sumo_integration/risk_and_eval_composite0920_seed_target.py")
