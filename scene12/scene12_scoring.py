# -*- coding: utf-8 -*-
"""Pure scoring formulas migrated from the scene5 reference; no simulator access."""
import csv
import logging
import math
from dataclasses import dataclass, field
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

        if len(samples) < 2:
            return
        jx = (sample.accel_vec[0] - prev.accel_vec[0]) / dt
        jy = (sample.accel_vec[1] - prev.accel_vec[1]) / dt
        sample.jerk = math.hypot(jx, jy)
