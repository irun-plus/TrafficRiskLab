# -*- coding: utf-8 -*-
"""scene8: manually started SUMO + OMNeT++, configurable effective-event target.

评分器迁移自 scene5/risk_and_eval_composite0920_seed_target.py。
沿用原 scene8 自车选取条件、横移和红色干预；背景车锁道时省略强推背景车。
原文件不修改，换道限制仅在本评估入口生效。
手工启动联合仿真后，将 SUMO_PORT 改成本次实际端口，再运行本文件。
"""
import csv
import json
import logging
import math
import os
from pathlib import Path
import random
import sys
from dataclasses import asdict, dataclass, field, replace
from datetime import datetime
from typing import Any, Dict, List, Optional, Tuple

if os.environ.get("SUMO_HOME"):
    _sumo_tools = str(Path(os.environ["SUMO_HOME"]) / "tools")
    if _sumo_tools not in sys.path:
        sys.path.insert(0, _sumo_tools)
try:
    import traci
except ImportError as exc:
    raise ImportError("请设置 SUMO_HOME 指向 SUMO 安装目录，或在当前 Python 环境安装 traci/sumolib") from exc

if __package__:
    from . import risk_and_eval_ as original_scene8
    from . import scene8_penetration as penetration
else:
    import risk_and_eval_ as original_scene8
    import scene8_penetration as penetration

# ===================== 人工实验配置 =====================
SUMO_HOST = "localhost"
SUMO_PORT = 64526  # 保持原值；每次人工启动后改为本次 SUMO 实际 TraCI 端口
CLIENT_ORDER = 2
RANDOM_SEED = 7  # 只控制 Python 随机选车；None 表示不固定
EVAL_EVENT_TARGET = 10  # 单次仿真累计有效风险事件数，不是重复实验次数
CYCLE_PERIOD_T = 4.5  # 保留 scene8 原值
ACTIVE_DURATION_T = 4.0  # 保留 scene8 原值；评分效率阈值仍沿用 scene5 的 3/6 秒
MAX_SIMULATION_TIME = 180000.0
KEEP_STEPPING_AFTER_TARGET = False  # True: 达标后继续TraCI同步；False: 达标保存后退出
OUTPUT_ROOT = Path(__file__).resolve().parent / "scene8_eval_results"
EFFICIENCY_RULE = "warning_collision_free_fixed_window_v1"
SCENE8_CONFIG_DIR = penetration.DEFAULT_DIRECTORY  # 读取工况清单；不在运行时改车流
MAINLINE_BACKGROUND_LANE_LOCK = True  # -10_2背景车禁自主换道，保留当前风险自车横移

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


@dataclass
class EpisodeResult:
    episode_id: int
    ego_id: str
    risk_type: Optional[str]
    risk_target_id: Optional[str]
    start_time: float
    end_time: float
    completion_time: Optional[float]
    completed: bool
    collision: bool
    reliability_success: bool
    safety_score: float
    performance_score: float
    comfort_score: float
    total_score: float
    s_time: float
    s_speed: float
    s_lat: float
    s_jerk: float
    task_time: Optional[float]
    completion_speed: Optional[float]
    traffic_avg_speed_at_completion: Optional[float]
    max_abs_lat_accel: float
    max_abs_jerk: float
    max_delta_v: float
    max_penetration_m: float
    max_collision_energy_j: float
    dynamic_q_at_finish: Optional[float]
    valid: bool
    notes: str = ""
    end_sample_time: Optional[float] = None
    end_speed: Optional[float] = None
    traffic_avg_speed_end: Optional[float] = None
    end_vehicle_present: Optional[bool] = None
    efficiency_status: str = "not_evaluated"
    efficiency_collision_seen: bool = False
    ego_type_id: Optional[str] = None
    risk_target_type_id: Optional[str] = None
    ego_driving_class: str = "unknown"
    risk_target_driving_class: str = "unknown"


class CompositeScoreEvaluator:
    """在原任务可靠性脚本基础上增加综合评分计算。

    用法：
    1. 选定 av0 后调用 start_episode()。
    2. 每个仿真步调用 step()。
    3. av0 有效期结束前调用 finish_episode()。
    4. 仿真结束后调用 summary()。
    """

    def __init__(self, config: Optional[CompositeScoreConfig] = None, logger: Optional[logging.Logger] = None):
        self.cfg = config or CompositeScoreConfig()
        self.logger = logger or logging.getLogger(__name__)
        self.episode_id = 0
        self.active: Optional[Dict[str, Any]] = None
        self.results: List[EpisodeResult] = []
        self._csv_header_written = False
        self._reset_csv()

    def _reset_csv(self):
        if not self.cfg.csv_path:
            return
        try:
            with open(self.cfg.csv_path, "x", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "episode_id", "ego_id", "risk_type", "risk_target_id",
                    "start_time", "end_time", "completion_time", "completed",
                    "collision", "reliability_success", "safety_score",
                    "performance_score", "comfort_score", "total_score",
                    "s_time", "s_speed", "s_lat", "s_jerk", "task_time",
                    "completion_speed", "traffic_avg_speed_at_completion",
                    "max_abs_lat_accel", "max_abs_jerk", "max_delta_v",
                    "max_penetration_m", "max_collision_energy_j", "dynamic_q_at_finish",
                    "valid", "notes"
                ])
            self._csv_header_written = True
        except Exception as e:
            self.logger.warning(f"[COMPOSITE] 无法初始化CSV输出 {self.cfg.csv_path}: {e}")

    def _append_csv(self, r: EpisodeResult):
        if not self.cfg.csv_path:
            return
        try:
            if not self._csv_header_written:
                self._reset_csv()
            with open(self.cfg.csv_path, "a", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    r.episode_id, r.ego_id, r.risk_type, r.risk_target_id,
                    f"{r.start_time:.3f}", f"{r.end_time:.3f}",
                    "" if r.completion_time is None else f"{r.completion_time:.3f}",
                    int(r.completed), int(r.collision), int(r.reliability_success),
                    f"{r.safety_score:.6f}", f"{r.performance_score:.6f}",
                    f"{r.comfort_score:.6f}", f"{r.total_score:.6f}",
                    f"{r.s_time:.6f}", f"{r.s_speed:.6f}",
                    f"{r.s_lat:.6f}", f"{r.s_jerk:.6f}",
                    "" if r.task_time is None else f"{r.task_time:.3f}",
                    "" if r.completion_speed is None else f"{r.completion_speed:.6f}",
                    "" if r.traffic_avg_speed_at_completion is None else f"{r.traffic_avg_speed_at_completion:.6f}",
                    f"{r.max_abs_lat_accel:.6f}", f"{r.max_abs_jerk:.6f}",
                    f"{r.max_delta_v:.6f}", f"{r.max_penetration_m:.6f}",
                    f"{r.max_collision_energy_j:.6f}",
                    "" if r.dynamic_q_at_finish is None else f"{r.dynamic_q_at_finish:.6f}",
                    int(r.valid), r.notes
                ])
        except Exception as e:
            self.logger.warning(f"[COMPOSITE] 写入CSV失败: {e}")

    def start_episode(self, ego_id: str, current_time: float, risk_type: Optional[str] = None,
                      risk_target_id: Optional[str] = None):
        if self.active is not None:
            self.finish_episode(current_time, notes="forced_finish_before_new_episode")
        self.episode_id += 1
        self.active = {
            "episode_id": self.episode_id,
            "ego_id": ego_id,
            "risk_type": risk_type,
            "risk_target_id": risk_target_id,
            "start_time": current_time,
            "samples": [],
            "collision": False,
            "collision_pairs": [],
            # 与原 [EVAL] 有效风险定义保持一致所需的碰撞信息
            "collision_other": None,
            "collision_same_lane": False,
            "max_delta_v": 0.0,
            "max_penetration_m": 0.0,
            "max_collision_energy_j": 0.0,
            # 与原 [EVAL] 有效风险定义保持一致所需的干预信息
            "red_triggered": False,
            "front_at_red": None,
            "completion_candidate_since": None,
            "completion_time": None,
            "completion_speed": None,
            "traffic_avg_speed_at_completion": None,
        }

    def update_risk_target(self, risk_target_id: Optional[str]):
        if self.active is not None and risk_target_id:
            self.active["risk_target_id"] = risk_target_id

    def mark_red_triggered(self, front_id: Optional[str] = None):
        """记录自车首次触发红色干预，以及该时刻的前车。

        原 [EVAL] 将“变红瞬间的前车 == 被选中制造风险的目标车”
        作为有效风险事件的重要判据，因此这里只记录第一次触发。
        """
        if self.active is None:
            return
        if not self.active["red_triggered"]:
            self.active["red_triggered"] = True
            self.active["front_at_red"] = front_id

    def _is_effective_risk(self, ep: Dict[str, Any], stopped: bool) -> Tuple[bool, str]:
        """复用原 [EVAL] 对“有效风险事件”的定义。

        情况1/2：已触发红色干预，且变红瞬间的前车就是人为制造风险的目标车；
        情况3：未触发红色干预，但换道风险车确实与自车发生碰撞，且碰撞时同车道。
        """
        risk_target_id = ep.get("risk_target_id")
        risk_type = ep.get("risk_type")
        red_triggered = bool(ep.get("red_triggered", False))
        front_at_red = ep.get("front_at_red")
        collision_other = ep.get("collision_other")
        collision_same_lane = bool(ep.get("collision_same_lane", False))

        if (red_triggered and
                front_at_red is not None and
                risk_target_id is not None and
                front_at_red == risk_target_id):
            return True, "red_target_match"

        if ((not red_triggered) and stopped and
                risk_type == "lane_change" and
                collision_other is not None and
                risk_target_id is not None and
                collision_other == risk_target_id and
                collision_same_lane):
            return True, "target_collision"

        return False, "not_effective_risk"

    def step(self, current_time: float):
        if self.active is None:
            return
        ego_id = self.active["ego_id"]
        if ego_id not in traci.vehicle.getIDList():
            return

        sample = self._make_sample(ego_id, current_time)
        if sample is None:
            return
        if self.active["samples"] and current_time <= self.active["samples"][-1].time:
            return
        self._update_accel_and_jerk(sample)
        self.active["samples"].append(sample)

        # 记录自车碰撞及 PDF 中的 Delta-v 严重程度。
        self._update_collision_state(current_time)

        # 完成时刻只记录第一次满足条件的时刻；舒适性仍按整个回合的最大值计算。
        if self.active["completion_time"] is None and not self.active["collision"]:
            if self._completion_candidate():
                if self.active["completion_candidate_since"] is None:
                    self.active["completion_candidate_since"] = current_time
                elif current_time - self.active["completion_candidate_since"] >= self.cfg.task_hold_time:
                    self.active["completion_time"] = current_time
                    self.active["completion_speed"] = sample.speed
                    self.active["traffic_avg_speed_at_completion"] = sample.traffic_avg_speed
            else:
                self.active["completion_candidate_since"] = None

    def finish_episode(self, current_time: float, notes: str = "") -> Optional[EpisodeResult]:
        if self.active is None:
            return None
        ep = self.active
        self.active = None
        samples: List[VehicleSample] = ep["samples"]
        if not samples:
            result = EpisodeResult(
                episode_id=ep["episode_id"], ego_id=ep["ego_id"], risk_type=ep["risk_type"],
                risk_target_id=ep["risk_target_id"], start_time=ep["start_time"], end_time=current_time,
                completion_time=None, completed=False, collision=ep["collision"], reliability_success=False,
                safety_score=0.0, performance_score=0.0, comfort_score=0.0, total_score=0.0,
                s_time=0.0, s_speed=0.0, s_lat=0.0, s_jerk=0.0, task_time=None,
                completion_speed=None, traffic_avg_speed_at_completion=None,
                max_abs_lat_accel=0.0, max_abs_jerk=0.0, max_delta_v=ep["max_delta_v"],
                max_penetration_m=ep["max_penetration_m"],
                max_collision_energy_j=ep["max_collision_energy_j"],
                dynamic_q_at_finish=None,
                valid=False, notes="no_samples;" + notes
            )
            self.results.append(result)
            self._append_csv(result)
            return result

        # ===== 与原 [EVAL] 完全统一“有效风险事件”口径 =====
        # 原 [EVAL] 在本轮结束时用 speed_end < 0.1 判断 stopped。
        final_speed = samples[-1].speed
        stopped = abs(final_speed) < 0.1
        effective_risk, effective_reason = self._is_effective_risk(ep, stopped)

        # 默认 score_only_effective_risk=True：只让原 [EVAL] 定义的有效风险进入 N。
        # 保留配置开关，若显式设为 False，则可用于调试时观察所有回合。
        valid = effective_risk if self.cfg.score_only_effective_risk else True
        completed = ep["completion_time"] is not None
        collision = bool(ep["collision"])

        # ===== 与原 [EVAL] 完全统一“可靠性成功”口径 =====
        # 原 [EVAL]：有效风险事件中，触发正确干预且回合结束时自车未停车 -> 成功。
        # “未变红但撞到指定换道风险车”的情况属于有效风险，但必定失败。
        reliability_success = bool(valid and ep.get("red_triggered", False) and not stopped)

        safety = self._calc_safety(ep)
        dynamic_q_at_finish = None if not collision else safety
        s_time, s_speed, performance = self._calc_performance(ep)
        s_lat, s_jerk, comfort = self._calc_comfort(samples)

        # 当前讨论约定：q_dyn 不作为综合评分失败阈值，作为安全性中间分参与加权。
        total = self._weighted_sum(safety, performance, comfort) if valid else 0.0

        task_time = None if ep["completion_time"] is None else ep["completion_time"] - ep["start_time"]
        result = EpisodeResult(
            episode_id=ep["episode_id"], ego_id=ep["ego_id"], risk_type=ep["risk_type"],
            risk_target_id=ep["risk_target_id"], start_time=ep["start_time"], end_time=current_time,
            completion_time=ep["completion_time"], completed=completed, collision=collision,
            reliability_success=reliability_success, safety_score=safety,
            performance_score=performance, comfort_score=comfort, total_score=total,
            s_time=s_time, s_speed=s_speed, s_lat=s_lat, s_jerk=s_jerk, task_time=task_time,
            completion_speed=ep["completion_speed"],
            traffic_avg_speed_at_completion=ep["traffic_avg_speed_at_completion"],
            max_abs_lat_accel=max(abs(x.accel_lat) for x in samples),
            max_abs_jerk=max(abs(x.jerk) for x in samples),
            max_delta_v=ep["max_delta_v"],
            max_penetration_m=ep["max_penetration_m"],
            max_collision_energy_j=ep["max_collision_energy_j"],
            dynamic_q_at_finish=dynamic_q_at_finish,
            valid=valid,
            notes=(notes + (";" if notes else "") + f"effective_reason={effective_reason};stopped={int(stopped)}")
        )
        self.results.append(result)
        self._append_csv(result)
        return result

    def summary(self) -> Dict[str, float]:
        valid_results = [r for r in self.results if r.valid]
        n = len(valid_results)
        if n == 0:
            return {
                "N": 0, "Ns": 0, "R": 0.0, "S": 0.0,
                "S_safety_avg": 0.0, "S_performance_avg": 0.0, "S_comfort_avg": 0.0
            }
        ns = sum(1 for r in valid_results if r.reliability_success)
        return {
            "N": float(n),
            "Ns": float(ns),
            "R": ns / float(n),
            "S": sum(r.total_score for r in valid_results) / float(n),
            "S_safety_avg": sum(r.safety_score for r in valid_results) / float(n),
            "S_performance_avg": sum(r.performance_score for r in valid_results) / float(n),
            "S_comfort_avg": sum(r.comfort_score for r in valid_results) / float(n),
        }

    def _make_sample(self, veh_id: str, current_time: float) -> Optional[VehicleSample]:
        try:
            pos = tuple(traci.vehicle.getPosition(veh_id))
            lane_id = traci.vehicle.getLaneID(veh_id)
            lane_pos = traci.vehicle.getLanePosition(veh_id)
            speed = float(traci.vehicle.getSpeed(veh_id))
            velocity = self._get_velocity_vector(veh_id)
            traffic_avg_speed = self._traffic_avg_speed(veh_id, pos)
            return VehicleSample(
                time=current_time, veh_id=veh_id, pos=pos, velocity=velocity,
                speed=speed, lane_id=lane_id, lane_pos=lane_pos,
                traffic_avg_speed=traffic_avg_speed
            )
        except traci.TraCIException:
            return None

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

        # 至少两个有效加速度样本后计算 jerk，避免初始零加速度造成伪峰值。
        if len(samples) < 2:
            return
        jx = (sample.accel_vec[0] - prev.accel_vec[0]) / dt
        jy = (sample.accel_vec[1] - prev.accel_vec[1]) / dt
        sample.jerk = math.hypot(jx, jy)

    def _update_collision_state(self, current_time: float):
        if self.active is None:
            return
        ego_id = self.active["ego_id"]
        try:
            collisions = traci.simulation.getCollisions()
        except Exception:
            return
        for c in collisions:
            collider = getattr(c, "collider", None)
            victim = getattr(c, "victim", None) or getattr(c, "collidee", None)
            if ego_id not in (collider, victim):
                continue
            other_id = victim if collider == ego_id else collider
            self.active["collision"] = True
            self.active["collision_pairs"].append((current_time, ego_id, other_id))

            # 原 [EVAL] 只记录第一次碰撞对象，并判断碰撞时两车是否同车道。
            if self.active.get("collision_other") is None:
                self.active["collision_other"] = other_id
                try:
                    if other_id:
                        ego_lane = traci.vehicle.getLaneID(ego_id)
                        other_lane = traci.vehicle.getLaneID(other_id)
                        self.active["collision_same_lane"] = (ego_lane == other_lane)
                except traci.TraCIException:
                    self.active["collision_same_lane"] = False

            metrics = self._estimate_collision_metrics(ego_id, other_id)
            self.active["max_delta_v"] = max(self.active["max_delta_v"], metrics["delta_v"])
            self.active["max_penetration_m"] = max(
                self.active["max_penetration_m"], metrics["penetration_m"]
            )
            self.active["max_collision_energy_j"] = max(
                self.active["max_collision_energy_j"], metrics["collision_energy_j"]
            )

    def _estimate_collision_metrics(self, ego_id: str, other_id: Optional[str]) -> Dict[str, float]:
        """估计碰撞严重度指标。

        返回：
        - delta_v: 碰撞导致的自车法向速度变化量，单位 m/s；
        - penetration_m: 基于两车等效半径和中心点距离的近似侵入深度，单位 m；
        - collision_energy_j: 基于约化质量和法向相对速度的碰撞能量，单位 J。

        说明：SUMO 的 collision 对象通常不直接给出真实接触面和侵入深度，
        因此这里采用车辆中心点位置向量 + 车辆长宽估计的等效半径进行近似。
        """
        zero_metrics = {
            "delta_v": 0.0,
            "penetration_m": 0.0,
            "collision_energy_j": 0.0,
        }
        if not other_id:
            return zero_metrics
        try:
            pe = tuple(traci.vehicle.getPosition(ego_id))
            pj = tuple(traci.vehicle.getPosition(other_id))
            ve = self._get_velocity_vector(ego_id)
            vj = self._get_velocity_vector(other_id)
        except traci.TraCIException:
            return zero_metrics

        dx, dy = pe[0] - pj[0], pe[1] - pj[1]
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            # 无法确定碰撞法向时，退化为相对速度大小。
            nx, ny = 1.0, 0.0
        else:
            nx, ny = dx / dist, dy / dist

        rel_vn = -((ve[0] - vj[0]) * nx + (ve[1] - vj[1]) * ny)
        rel_vn = max(0.0, rel_vn)

        ego_mass = self._get_vehicle_mass(ego_id, self.cfg.ego_mass_kg)
        other_mass = self._get_vehicle_mass(other_id, self.cfg.other_mass_kg)
        mass_sum = max(1e-6, ego_mass + other_mass)

        delta_v = (1.0 + self.cfg.restitution_e) * other_mass / mass_sum * rel_vn

        ego_radius = self._get_vehicle_radius(ego_id)
        other_radius = self._get_vehicle_radius(other_id)
        penetration_m = max(0.0, ego_radius + other_radius - dist)

        reduced_mass = ego_mass * other_mass / mass_sum
        collision_energy_j = 0.5 * reduced_mass * rel_vn * rel_vn

        return {
            "delta_v": float(delta_v),
            "penetration_m": float(penetration_m),
            "collision_energy_j": float(collision_energy_j),
        }

    def _estimate_delta_v(self, ego_id: str, other_id: Optional[str]) -> float:
        """兼容旧接口：只返回 Delta-v。"""
        return self._estimate_collision_metrics(ego_id, other_id)["delta_v"]

    def _get_vehicle_radius(self, veh_id: str) -> float:
        """由车辆长宽估计二维等效半径；失败时回退到默认半径。"""
        try:
            length = float(traci.vehicle.getLength(veh_id))
            width = float(traci.vehicle.getWidth(veh_id))
            if length > 0 and width > 0:
                return 0.5 * math.hypot(length, width)
        except Exception:
            pass
        return float(self.cfg.default_vehicle_radius_m)

    def _get_vehicle_mass(self, veh_id: str, default_mass: float) -> float:
        """读取车辆质量；若 SUMO 未配置质量参数，则使用配置默认值。

        可在 SUMO/TraCI 中为车辆或车型设置 mass_kg、vehicleMass、mass、weight_kg
        等参数，代码会优先读取这些参数。
        """
        if not self.cfg.use_vehicle_specific_mass:
            return float(default_mass)

        param_keys = ("mass_kg", "vehicleMass", "mass", "weight_kg")
        for key in param_keys:
            try:
                value = traci.vehicle.getParameter(veh_id, key)
                if value not in (None, ""):
                    mass = float(value)
                    if mass > 0:
                        return mass
            except Exception:
                pass

        try:
            type_id = traci.vehicle.getTypeID(veh_id)
            if hasattr(traci, "vehicletype"):
                for key in param_keys:
                    try:
                        value = traci.vehicletype.getParameter(type_id, key)
                        if value not in (None, ""):
                            mass = float(value)
                            if mass > 0:
                                return mass
                    except Exception:
                        pass
        except Exception:
            pass

        return float(default_mass)

    def _completion_candidate(self) -> bool:
        if self.active is None:
            return False
        samples: List[VehicleSample] = self.active["samples"]
        if not samples:
            return False
        current = samples[-1]
        target_id = self.active.get("risk_target_id")
        risk_type = self.active.get("risk_type")
        if not target_id:
            return False
        if target_id not in traci.vehicle.getIDList():
            # 风险目标离开仿真区域，可认为风险已解除。
            return self._is_current_state_stable(current)

        action_done = self._is_action_done(current, target_id, risk_type)
        risk_cleared = self._is_risk_cleared(current, target_id, risk_type)
        stable = self._is_current_state_stable(current)
        return action_done and risk_cleared and stable

    def _is_action_done(self, current: VehicleSample, target_id: str, risk_type: Optional[str]) -> bool:
        try:
            target_lane = traci.vehicle.getLaneID(target_id)
            target_speed = traci.vehicle.getSpeed(target_id)
        except traci.TraCIException:
            return True
        if risk_type == "slowdown":
            changed_lane = current.lane_id != target_lane
            slowed_enough = current.speed <= max(self.cfg.completion_speed_threshold_mps, target_speed + 2.0)
            return changed_lane or slowed_enough
        if risk_type == "lane_change":
            return current.lane_id != target_lane
        # 通用规则：系统已触发干预且风险已解除。
        return bool(self.active.get("red_triggered"))

    def _is_risk_cleared(self, current: VehicleSample, target_id: str, risk_type: Optional[str]) -> bool:
        try:
            target_pos = tuple(traci.vehicle.getPosition(target_id))
            target_vel = self._get_velocity_vector(target_id)
            target_lane = traci.vehicle.getLaneID(target_id)
        except traci.TraCIException:
            return True

        dx = target_pos[0] - current.pos[0]
        dy = target_pos[1] - current.pos[1]
        dist = math.hypot(dx, dy)
        ttc = self._pair_ttc(current.pos, current.velocity, target_pos, target_vel)

        if risk_type == "lane_change":
            if current.lane_id != target_lane and dist >= self.cfg.safe_distance_m:
                return True
            return ttc is not None and ttc >= self.cfg.safe_ttc_s

        if risk_type == "slowdown":
            if current.lane_id != target_lane and dist >= self.cfg.safe_distance_m:
                return True
            if dist >= self.cfg.safe_distance_m and (ttc is None or ttc >= self.cfg.safe_ttc_s):
                return True
            return False

        return dist >= self.cfg.safe_distance_m and (ttc is None or ttc >= self.cfg.safe_ttc_s)

    def _is_current_state_stable(self, current: VehicleSample) -> bool:
        return (abs(current.accel_long) <= self.cfg.stable_accel_abs_max and
                abs(current.accel_lat) <= self.cfg.a_lat_max and
                abs(current.jerk) <= self.cfg.stable_jerk_abs_max)

    def _traffic_avg_speed(self, ego_id: str, ego_pos: Tuple[float, float]) -> Optional[float]:
        speeds = []
        try:
            for vid in traci.vehicle.getIDList():
                if vid == ego_id:
                    continue
                try:
                    pos = traci.vehicle.getPosition(vid)
                    if math.hypot(pos[0] - ego_pos[0], pos[1] - ego_pos[1]) <= self.cfg.traffic_avg_radius_m:
                        speeds.append(float(traci.vehicle.getSpeed(vid)))
                except traci.TraCIException:
                    continue
        except traci.TraCIException:
            return None
        if not speeds:
            return None
        return sum(speeds) / float(len(speeds))

    def _get_velocity_vector(self, veh_id: str) -> Tuple[float, float]:
        try:
            if hasattr(traci.vehicle, "getVelocity"):
                vx, vy = traci.vehicle.getVelocity(veh_id)
                return float(vx), float(vy)
        except Exception:
            pass
        speed = float(traci.vehicle.getSpeed(veh_id))
        angle_deg = float(traci.vehicle.getAngle(veh_id))
        # SUMO angle: 0 deg = north, 90 deg = east. Convert to x-east/y-north.
        theta = math.radians(90.0 - angle_deg)
        return speed * math.cos(theta), speed * math.sin(theta)

    @staticmethod
    def _pair_ttc(pos_a: Tuple[float, float], vel_a: Tuple[float, float],
                  pos_b: Tuple[float, float], vel_b: Tuple[float, float]) -> Optional[float]:
        rx, ry = pos_b[0] - pos_a[0], pos_b[1] - pos_a[1]
        rvx, rvy = vel_a[0] - vel_b[0], vel_a[1] - vel_b[1]
        dist = math.hypot(rx, ry)
        if dist < 1e-6:
            return 0.0
        closing_speed = (rvx * rx + rvy * ry) / dist
        if closing_speed <= 1e-6:
            return None
        return dist / closing_speed


class Scene8ScoreEvaluator(CompositeScoreEvaluator):
    """沿用评分公式；scene8 避碰任务只在完整观察窗结束时确认。"""

    def _is_effective_risk(self, ep, stopped):
        return ep.get("scene8_effective", False), ep.get("scene8_reason", "not_set")

    def _completion_candidate(self):
        # 不再用固定距离/TTC和稳定保持时间提前判定 scene8 的避碰任务完成。
        # 固定窗口结束前仍可能碰撞，须等 finish_episode() 才确认。
        return False

    def finish_episode(self, current_time, notes="", complete_window=False, protected_present=None,
                       window_collision_seen=False):
        if self.active is None:
            return None
        ep = self.active
        samples = ep["samples"]
        last = samples[-1] if samples else None
        fresh_endpoint = bool(last is not None and
                              math.isclose(last.time, current_time, rel_tol=0.0, abs_tol=1e-6))
        has_endpoint = bool(complete_window and protected_present is True and fresh_endpoint)
        red_match = bool(ep.get("red_triggered") and ep.get("front_at_red") is not None
                         and ep.get("front_at_red") == ep.get("risk_target_id"))
        efficiency_collision_seen = bool(ep["collision"] or window_collision_seen)
        if not complete_window or current_time - ep["start_time"] < ACTIVE_DURATION_T - 1e-8:
            status = "incomplete_window"
        elif not red_match:
            status = "no_matching_warning"
        elif efficiency_collision_seen:
            status = "collision"
        elif protected_present is not True:
            status = "vehicle_absent_at_window_end"
        elif not fresh_endpoint:
            status = "missing_endpoint_sample"
        elif last.traffic_avg_speed is None:
            status = "completed_missing_traffic_reference"
        else:
            status = "completed_at_window_end"

        completed = status in {"completed_at_window_end", "completed_missing_traffic_reference"}
        ep["completion_time"] = current_time if completed else None
        ep["completion_speed"] = last.speed if completed else None
        ep["traffic_avg_speed_at_completion"] = last.traffic_avg_speed if completed else None
        details = f"efficiency_rule={EFFICIENCY_RULE};efficiency_status={status}"
        result = super().finish_episode(current_time, notes=notes + (";" if notes else "") + details)
        result.end_sample_time = last.time if last is not None else None
        result.end_speed = last.speed if has_endpoint else None
        result.traffic_avg_speed_end = last.traffic_avg_speed if has_endpoint else None
        result.end_vehicle_present = protected_present if complete_window else None
        result.efficiency_status = status
        result.efficiency_collision_seen = efficiency_collision_seen
        return result


def _speed_or_zero(vid):
    if not vid:
        return 0.0
    try:
        return float(traci.vehicle.getSpeed(vid))
    except (traci.TraCIException, KeyError):
        # 与原 scene8 一致：离网/无法读取末速按停止处理，并在 notes 记录离网。
        return 0.0


class Scene8Episode:
    """一次汇入注入；只结算一个受保护后车，预警前即缓存周边车辆。"""

    def __init__(self, merger_id, start_time, config):
        self.merger_id = merger_id
        self.start_time = start_time
        self.cfg = replace(config, csv_path="")
        self.observers = {}
        self.red_vehicle = None
        self.red_front = None
        self.red_seen = set()
        self.collision_other = None
        self.collision_same_lane = False
        self.collision_angle = None
        # Efficiency needs the whole window, including collisions before observer creation.
        # Keep this history separate from the original validity/safety collision criteria.
        self.efficiency_collision_vehicles = set()
        self.rear_boosted = False
        self.boosted_rear = None
        self.last_time = None
        self.last_ids = set()
        self.last_merger_speed = 0.0
        self.vehicle_type_ids = {}

    def _observer(self, vid):
        if vid and vid != self.merger_id and vid not in self.observers:
            evaluator = Scene8ScoreEvaluator(self.cfg)
            evaluator.start_episode(vid, self.start_time, "merge", self.merger_id)
            self.observers[vid] = evaluator
        return self.observers.get(vid)

    def observe(self, current_time):
        if self.last_time is not None and current_time <= self.last_time:
            return
        self.last_time = current_time
        ids = list(traci.vehicle.getIDList())
        self.last_ids = set(ids)
        for vid in ids:
            if vid not in self.vehicle_type_ids:
                try:
                    self.vehicle_type_ids[vid] = traci.vehicle.getTypeID(vid)
                except (traci.TraCIException, KeyError):
                    pass
        self.last_merger_speed = _speed_or_zero(self.merger_id)
        try:
            merger_pos = traci.vehicle.getPosition(self.merger_id)
        except (traci.TraCIException, KeyError):
            merger_pos = None

        # 不按“是否已预警”筛选采样对象，避免从干预开始后才采样。
        for vid in ids:
            if vid == self.merger_id:
                continue
            if merger_pos is not None:
                try:
                    pos = traci.vehicle.getPosition(vid)
                    if math.hypot(pos[0] - merger_pos[0], pos[1] - merger_pos[1]) <= 100.0:
                        self._observer(vid)
                except (traci.TraCIException, KeyError):
                    pass
            color = traci.vehicle.getColor(vid)
            is_red = len(color) >= 3 and color[0] >= 250 and color[1] <= 5 and color[2] <= 5
            if is_red and vid not in self.red_seen:
                self.red_seen.add(vid)
                leader = traci.vehicle.getLeader(vid, 100.0)
                front = leader[0] if leader and leader[0] else None
                if self.red_vehicle is None and front == self.merger_id:
                    self.red_vehicle, self.red_front = vid, front
                    observer = self._observer(vid)
                    observer.mark_red_triggered(front)

        collisions = traci.simulation.getCollisions()
        for collision in collisions:
            collider = getattr(collision, "collider", None)
            victim = getattr(collision, "victim", None) or getattr(collision, "collidee", None)
            self.efficiency_collision_vehicles.update(vid for vid in (collider, victim) if vid)
            if self.merger_id not in (collider, victim):
                continue
            other = victim if collider == self.merger_id else collider
            self._observer(other)
            if self.collision_other is None and other:
                self.collision_other = other
                try:
                    self.collision_same_lane = (
                        traci.vehicle.getLaneID(other) == traci.vehicle.getLaneID(self.merger_id)
                    )
                    self.collision_angle = traci.vehicle.getAngle(self.merger_id)
                except (traci.TraCIException, KeyError):
                    self.collision_same_lane = False

        # 必须在 runner 的“冻结/移到应急车道”操作之前读碰撞状态和运动学数据。
        for observer in self.observers.values():
            observer.step(current_time)

    def finish(self, current_time, complete_window=True):
        if complete_window:
            red_speed = _speed_or_zero(self.red_vehicle)
            merger_speed = _speed_or_zero(self.merger_id)
            ids = set(traci.vehicle.getIDList())
        else:
            # 断线/中断后仅用已缓存数据写无效回合，不能再次读取已断开的 TraCI。
            cached = self.observers.get(self.red_vehicle)
            samples = cached.active["samples"] if cached and cached.active else []
            red_speed = samples[-1].speed if samples else 0.0
            merger_speed = self.last_merger_speed
            ids = self.last_ids
        red_match = self.red_vehicle is not None and self.red_front == self.merger_id
        success = bool(red_match and abs(red_speed) >= 0.1)
        collision_failure = bool(
            abs(merger_speed) < 0.1 and self.collision_other is not None
            and self.collision_same_lane and self.collision_angle is not None
            and self.collision_angle > 75.0
        )
        valid = bool(complete_window and (success or collision_failure))
        if not complete_window:
            reason = "incomplete_window"
        elif success:
            reason = "red_target_match_moving"
        elif collision_failure:
            reason = "stopped_merger_same_lane_collision_angle_gt_75"
        elif red_match:
            reason = "red_stopped_without_qualifying_collision"
        else:
            reason = "no_qualifying_warning_or_collision"

        # 原判据成功优先；失败则评估真实碰撞后车，而非另一辆曾变红的车。
        protected_id = (self.red_vehicle if success else
                        self.collision_other if collision_failure else self.red_vehicle)
        observer = self._observer(protected_id)
        if observer is None:
            observer = Scene8ScoreEvaluator(self.cfg)
            observer.start_episode("", self.start_time, "merge", self.merger_id)
        observer.active["scene8_effective"] = valid
        observer.active["scene8_reason"] = reason
        notes = (
            f"scene8_reason={reason};merger={self.merger_id};red_vehicle={self.red_vehicle};"
            f"red_front={self.red_front};red_speed_end={red_speed:.6f};"
            f"merger_speed_end={merger_speed:.6f};collision_other={self.collision_other};"
            f"collision_same_lane={int(self.collision_same_lane)};collision_angle={self.collision_angle};"
            f"protected_present={int(protected_id in ids)};complete_window={int(complete_window)};"
            f"candidate_count={len(self.observers)}"
        )
        result = observer.finish_episode(current_time, notes=notes, complete_window=complete_window,
                                         protected_present=(protected_id in ids) if complete_window else None,
                                         window_collision_seen=protected_id in self.efficiency_collision_vehicles)
        if valid and not result.valid:
            raise RuntimeError("有效风险事件没有后车运动学样本，不能生成综合评分")
        # 末速和有效性只使用上面的原 scene8 判据；防止离网后用旧样本误判成功。
        result.reliability_success = bool(valid and success)
        result.ego_type_id = self.vehicle_type_ids.get(protected_id)
        result.risk_target_type_id = self.vehicle_type_ids.get(self.merger_id)
        result.ego_driving_class = penetration.driving_class(result.ego_type_id)
        result.risk_target_driving_class = penetration.driving_class(result.risk_target_type_id)
        return result


class Scene8Experiment:
    """统一记录与聚合；目标达成后不再接收新的计分回合。"""

    def __init__(self, config=None, event_target=EVAL_EVENT_TARGET, output_dir=None):
        if event_target <= 0:
            raise ValueError("event_target 必须为正整数")
        self.cfg = replace(config or CompositeScoreConfig(), csv_path="")
        self.event_target = event_target
        self.evaluator = CompositeScoreEvaluator(self.cfg)
        self.traffic_tracker = penetration.PenetrationTracker()
        self.output_dir = Path(output_dir) if output_dir is not None else None
        self.columns = ["effective_event_id"] + list(EpisodeResult.__dataclass_fields__)
        if self.output_dir is not None:
            with (self.output_dir / "episodes.csv").open("x", newline="", encoding="utf-8-sig") as f:
                csv.DictWriter(f, fieldnames=self.columns).writeheader()

    @property
    def target_reached(self):
        return sum(r.valid for r in self.evaluator.results) >= self.event_target

    def observe_traffic(self, vehicle_api):
        types = {}
        for vid in vehicle_api.getIDList():
            cached = self.traffic_tracker.types.get(vid)
            if penetration.driving_class(cached) != "unknown":
                types[vid] = cached
                continue
            try:
                types[vid] = vehicle_api.getTypeID(vid)
            except (traci.TraCIException, KeyError):
                types[vid] = None
        self.traffic_tracker.observe(types)

    def add_result(self, result):
        if self.target_reached:
            return False
        result.episode_id = len(self.evaluator.results) + 1
        self.evaluator.results.append(result)
        if self.output_dir is not None:
            row = asdict(result)
            row["effective_event_id"] = sum(r.valid for r in self.evaluator.results) if result.valid else ""
            with (self.output_dir / "episodes.csv").open("a", newline="", encoding="utf-8") as f:
                csv.DictWriter(f, fieldnames=self.columns).writerow(row)
        return True

    def summary(self):
        result = self.evaluator.summary()
        result["N"], result["Ns"] = int(result["N"]), int(result["Ns"])
        result["attempts"] = len(self.evaluator.results)
        result["invalid_attempts"] = result["attempts"] - result["N"]
        result["event_target"] = self.event_target
        result["target_reached"] = self.target_reached
        result["efficiency_rule"] = EFFICIENCY_RULE
        result["traffic_penetration"] = self.traffic_tracker.summary()
        result["efficiency_completed_effective_events"] = sum(
            r.valid and r.completed for r in self.evaluator.results
        )
        result["efficiency_missing_traffic_reference_effective_events"] = sum(
            r.valid and r.efficiency_status == "completed_missing_traffic_reference"
            for r in self.evaluator.results
        )
        if result["N"] == 0:
            for key in ("R", "S", "S_safety_avg", "S_performance_avg", "S_comfort_avg"):
                result[key] = None
        return result

    def write_summary(self, status, metadata, simulation_time, termination_reason=None):
        report = self.summary()
        report.update(status=status, simulation_time_s=simulation_time,
                      termination_reason=termination_reason, metadata=metadata,
                      scoring_config=asdict(self.cfg))
        if self.output_dir is not None:
            with (self.output_dir / "summary.json").open("w", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2, allow_nan=False)
        return report


class ManualSumoClient(original_scene8.SumoClient):
    """只连接人工启动的服务；修复超时属性和原关闭接口，不启动 SUMO。"""

    def __init__(self):
        self.timeout = 1.0
        super().__init__(host=SUMO_HOST, port=SUMO_PORT, client_order=CLIENT_ORDER, num_retries=10)

    def close(self):
        if self.connected:
            try:
                traci.close(wait=False)
            except (traci.exceptions.FatalTraCIError, OSError):
                logging.debug("TraCI 已断开", exc_info=True)
        self.connected = False


def _select_merger():
    """沿用原选车条件和自车横移；锁道时不再强推旁边的背景车。"""
    if not MAINLINE_BACKGROUND_LANE_LOCK:
        return original_scene8.select_av0()
    candidates = []
    for vid in traci.vehicle.getIDList():
        try:
            if (traci.vehicle.getLaneID(vid) == "-10_1"
                    and 0.0 <= traci.vehicle.getLanePosition(vid) <= 50.0):
                candidates.append(vid)
        except traci.TraCIException:
            continue
    if not candidates:
        return None
    vid = random.choice(candidates)
    traci.vehicle.setColor(vid, (0, 0, 255))
    traci.vehicle.setSpeedMode(vid, 0)
    traci.vehicle.setLaneChangeMode(vid, 0)
    traci.vehicle.setMaxSpeedLat(vid, 2.5)
    traci.vehicle.changeSublane(vid, 3.5)
    traci.vehicle.setAcceleration(vid, -2, 2)
    logging.info("选定风险自车: %s；保留横移，不强推-10_2背景车", vid)
    return vid


def _lock_mainline_background(saved_modes, merger_id=None, collision_ids=()):
    """每步在干预后限自主换道；保留安全位，离开车道后恢复原模式。"""
    ids = set(traci.vehicle.getIDList())
    for vid in list(saved_modes):
        if vid not in ids:
            saved_modes.pop(vid)
    for vid in ids:
        if vid == merger_id or vid in collision_ids:
            # 风险自车和碰撞恢复有独立控制，不能用旧模式覆盖。
            saved_modes.pop(vid, None)
            continue
        try:
            lane = traci.vehicle.getLaneID(vid)
            if lane != "-10_2" and vid not in saved_modes:
                continue
            mode = traci.vehicle.getLaneChangeMode(vid)
            if lane == "-10_2":
                original, applied = saved_modes.get(vid, (mode, None))
                if applied is not None and mode != applied:
                    original = mode  # 保存红车干预等外部控制最新要求的模式。
                locked = mode & 0x300  # 仅保留bit8/9安全位，关闭自主换道及自主子车道移动。
                if mode != locked:
                    traci.vehicle.setLaneChangeMode(vid, locked)
                saved_modes[vid] = (original, locked)
            else:
                original, applied = saved_modes.pop(vid)
                if mode == applied:
                    traci.vehicle.setLaneChangeMode(vid, original)
        except (traci.TraCIException, KeyError):
            logging.debug("背景车限换道时车辆已离网: %s", vid)


def _boost_rear(event):
    """沿用原 scene8 风险注入；保留持续控制，不启用被注释的 0.5 秒释放。"""
    if event.rear_boosted:
        return
    try:
        if traci.vehicle.getLaneID(event.merger_id) != "-10_2":
            return
        follower = traci.vehicle.getFollower(event.merger_id, 50.0)
        if follower and follower[0] and follower[1] > 5.0:
            rear_id = follower[0]
            event._observer(rear_id)
            traci.vehicle.setSpeedMode(rear_id, 0)
            traci.vehicle.setSpeed(rear_id, traci.vehicle.getSpeed(rear_id) + 2.0)
            event.rear_boosted, event.boosted_rear = True, rear_id
    except traci.TraCIException:
        logging.debug("汇入车或后车已离网", exc_info=True)


def _recover_collisions(current_time, collided):
    """保留原碰撞后停止、0.1 秒后移至 -10_0 的行为；不删除车辆。"""
    ids = set(traci.vehicle.getIDList())
    for collision in traci.simulation.getCollisions():
        pair = (getattr(collision, "collider", None),
                getattr(collision, "victim", None) or getattr(collision, "collidee", None))
        for vid in set(pair) - {None}:
            if vid in ids and vid not in collided:
                try:
                    collided[vid] = [current_time, traci.vehicle.getLanePosition(vid), False]
                except traci.TraCIException:
                    continue
    for vid, (t0, pos, moved) in list(collided.items()):
        if vid not in ids:
            collided.pop(vid, None)
            continue
        if moved:
            continue
        try:
            traci.vehicle.setSpeedMode(vid, 0)
            traci.vehicle.setLaneChangeMode(vid, 0)
            traci.vehicle.setSpeed(vid, 0)
            if current_time - t0 >= 0.1:
                length = traci.lane.getLength("-10_0")
                traci.vehicle.moveTo(vid, "-10_0", max(0.0, min(pos, length - 0.1)))
                traci.vehicle.changeSublane(vid, -3.5)
                traci.vehicle.setColor(vid, (255, 255, 255))
                collided[vid][2] = True
        except traci.TraCIException:
            logging.debug("碰撞车恢复失败: %s", vid, exc_info=True)


def _release_merger(merger_id):
    try:
        traci.vehicle.setSpeedMode(merger_id, -1)
        traci.vehicle.setColor(merger_id, (255, 255, 0))
    except traci.TraCIException:
        pass


def _log_result(result, experiment):
    summary = experiment.summary()
    logging.info(
        "[EPISODE] attempt=%d effective=%d/%d valid=%d protected=%s merger=%s "
        "R_success=%d collision=%d completed=%d S=%.6f safety=%.6f efficiency=%.6f comfort=%.6f %s",
        result.episode_id, summary["N"], experiment.event_target, result.valid,
        result.ego_id or "none", result.risk_target_id, result.reliability_success,
        result.collision, result.completed, result.total_score, result.safety_score,
        result.performance_score, result.comfort_score, result.notes,
    )


def main():
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output_dir = OUTPUT_ROOT / stamp
    output_dir.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s",
        handlers=[logging.FileHandler(str(output_dir / "evaluation.log"), encoding="utf-8"),
                  logging.StreamHandler()], force=True,
    )
    if RANDOM_SEED is not None:
        random.seed(RANDOM_SEED)
    config = CompositeScoreConfig()
    experiment = Scene8Experiment(config, EVAL_EVENT_TARGET, output_dir)
    metadata = dict(
        scene="scene8", python_random_seed=RANDOM_SEED,
        seed_scope="Python random.choice only; SUMO/OMNeT++ seeds are externally controlled",
        sumo_host=SUMO_HOST, sumo_port=SUMO_PORT, client_order=CLIENT_ORDER,
        cycle_period_s=CYCLE_PERIOD_T, observation_window_s=ACTIVE_DURATION_T,
        keep_stepping_after_target=KEEP_STEPPING_AFTER_TARGET,
        reliability_definition="Original scene8: matched warning with rear moving; otherwise qualifying merger collision",
        scoring_reference="scene5/risk_and_eval_composite0920_seed_target.py",
        changes_to_scoring="initial jerk warmup; scene8 protected rear; fixed-window avoidance efficiency; original scene8 validity",
        efficiency_rule=EFFICIENCY_RULE,
        efficiency_completion="Matched warning and no protected-vehicle collision throughout a complete window, with a fresh endpoint sample",
        efficiency_time_origin="Risk injection start to observation-window end; not warning latency",
        efficiency_missing_traffic_reference="Keep original formula: missing reference gives s_speed=0 and an explicit missing-data status",
        penetration_profile=penetration.load_profile(SCENE8_CONFIG_DIR),
        mainline_background_lane_lock=dict(
            enabled=MAINLINE_BACKGROUND_LANE_LOCK, lane_id="-10_2",
            rule="background_no_autonomous_lane_change_v1",
            merger_lateral_injection_preserved=True,
            selector_forced_background_lateral_move_disabled=MAINLINE_BACKGROUND_LANE_LOCK,
            safety_bits_preserved=True,
        ),
    )
    logging.info("输出目录: %s", output_dir)
    logging.info("[CONFIG] port=%d Python_seed=%s effective_target=%d", SUMO_PORT, RANDOM_SEED, EVAL_EVENT_TARGET)
    logging.info("[PENETRATION] configured_CAV_percent=%s profile_status=%s; on-disk files only, restart simulation after switching",
                 metadata["penetration_profile"]["configured_cav_percent"],
                 metadata["penetration_profile"]["status"])
    experiment.write_summary("connecting", metadata, 0.0)
    simulation = None
    event = None
    current_time = 0.0
    last_selection = -1e9
    status = "simulation_ended_before_target"
    termination_reason = None
    collided = {}
    background_lane_modes = {}
    controller = original_scene8.RedInterveneController()
    try:
        simulation = ManualSumoClient()
        if not simulation.connected:
            status = "connection_failed"
            return 1
        metadata["sumo_version"] = traci.getVersion()
        metadata["sumo_step_length_s"] = traci.simulation.getDeltaT()
        current_time = traci.simulation.getTime()
        logging.info("已连接人工启动的联合仿真；背景车限换道=%s；自车横移和有效事件判据保留",
                     MAINLINE_BACKGROUND_LANE_LOCK)
        while simulation.connected and current_time < MAX_SIMULATION_TIME:
            if not experiment.target_reached:
                experiment.observe_traffic(traci.vehicle)
                if event is None and current_time - last_selection >= CYCLE_PERIOD_T:
                    merger_id = _select_merger()
                    if merger_id:
                        event = Scene8Episode(merger_id, current_time, config)
                        last_selection = current_time
                        try:
                            traci.gui.trackVehicle("View #0", merger_id)
                            traci.gui.setZoom("View #0", 400.0)
                        except traci.TraCIException:
                            # 无 GUI 时保留已经选中的风险车。
                            logging.debug("当前没有 SUMO GUI，继续计算")
                if event is not None:
                    _boost_rear(event)
                    event.observe(current_time)
                    if current_time - event.start_time >= ACTIVE_DURATION_T:
                        result = event.finish(current_time)
                        merger_id = event.merger_id
                        event = None
                        experiment.add_result(result)
                        _log_result(result, experiment)
                        _release_merger(merger_id)
                        status = "target_reached" if experiment.target_reached else "running"
                        report = experiment.write_summary(status, metadata, current_time)
                        if experiment.target_reached:
                            logging.info(
                                "[SUMMARY] N=%d Ns=%d R=%.6f S=%.6f safety=%.6f efficiency=%.6f comfort=%.6f",
                                report["N"], report["Ns"], report["R"], report["S"],
                                report["S_safety_avg"], report["S_performance_avg"], report["S_comfort_avg"],
                            )
                            logging.info("%d 个有效风险事件已完成；结果已保存并冻结", EVAL_EVENT_TARGET)
                            if not KEEP_STEPPING_AFTER_TARGET:
                                break
                            logging.info("停止新增风险注入，继续推进联合仿真；可手工结束或按 Ctrl+C")

            _recover_collisions(current_time, collided)
            for vid in traci.vehicle.getIDList():
                controller.apply(vid, current_time)
            if MAINLINE_BACKGROUND_LANE_LOCK:
                _lock_mainline_background(background_lane_modes,
                                          event.merger_id if event is not None else None, collided)
            if not simulation.tick():
                termination_reason = "traci_step_failed"
                status = "target_reached" if experiment.target_reached else "connection_lost"
                break
            current_time = traci.simulation.getTime()
        if not experiment.target_reached and termination_reason is None:
            status = "simulation_ended_before_target"
            termination_reason = "simulation_time_limit_or_disconnect"
    except KeyboardInterrupt:
        termination_reason = "user_interrupt"
        status = "target_reached" if experiment.target_reached else "interrupted_before_target"
        logging.info("用户结束评估，保存已有结果")
    except Exception:
        termination_reason = "exception"
        status = "target_reached" if experiment.target_reached else "error"
        logging.exception("评估异常；未完成回合不计入有效事件")
    finally:
        try:
            if event is not None:
                try:
                    experiment.add_result(event.finish(current_time, complete_window=False))
                    if simulation is not None and simulation.connected:
                        _release_merger(event.merger_id)
                except Exception:
                    logging.exception("未完成回合的附加记录失败，仍保存已有事件汇总")
            report = experiment.write_summary(status, metadata, current_time, termination_reason)
            logging.info("最终状态=%s N=%d/%d Ns=%d 输出=%s", status, report["N"],
                         EVAL_EVENT_TARGET, report["Ns"], output_dir)
        finally:
            if simulation is not None:
                simulation.close()
    return 0 if experiment.target_reached else 2


if __name__ == "__main__":
    sys.exit(main())
