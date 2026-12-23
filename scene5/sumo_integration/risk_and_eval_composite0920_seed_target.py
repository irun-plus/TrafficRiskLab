from sumolib import checkBinary
import math
import random
import time
import collections
import enum
import logging
import os
import sumolib  # pylint: disable=import-error
import traci  # pylint: disable=import-error
import csv  # ===== ADD: for trace recording =====
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

# ==================================================================================================
# -- 实验随机种子：每次重复实验只需要修改这里 ------------------------------------------------------
# ==================================================================================================
RANDOM_SEED = 7  # 例如依次改为 1、2、3、4、5
EVAL_EVENT_TARGET = 10  # 达到多少个有效风险事件后输出一次 EVAL/COMPOSITE 汇总，可改为20、25等

### 风险评估1 ###

# ==================================================================================================
# -- risk scene -------------------------------------------------------------------------------
# ==================================================================================================
def get_surrounding_vehicles_traci(ego_vehicle_id, dist=100):
    """获取指定车辆周围前后左右最近的车辆ID及距离"""
    result = {
        "front": None,
        "rear": None,
        "left": None,
        "right": None,
        "distances": {
            "front": None,
            "rear": None,
            "left": None,
            "right": None
        }
    }

    if ego_vehicle_id not in traci.vehicle.getIDList():
        return result

    try:
        # 获取前方车辆
        leader_info = traci.vehicle.getLeader(ego_vehicle_id, dist)
        if leader_info is not None and leader_info[0] != "":
            result["front"] = leader_info[0]
            result["distances"]["front"] = leader_info[1]

        # 获取后方车辆
        follower_info = traci.vehicle.getFollower(ego_vehicle_id, dist)
        if follower_info is not None and follower_info[0] != "":
            result["rear"] = follower_info[0]
            result["distances"]["rear"] = follower_info[1]

        # 获取左侧车辆
        left_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000010)
        if left_leaders and len(left_leaders) > 0:
            left_leaders_list = list(left_leaders)
            left_leaders_list.sort(key=lambda x: abs(x[1]))
            result["left"] = left_leaders_list[0][0]
            result["distances"]["left"] = left_leaders_list[0][1]

        # 获取右侧车辆
        right_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000011)
        if right_leaders and len(right_leaders) > 0:
            right_leaders_list = list(right_leaders)
            right_leaders_list.sort(key=lambda x: abs(x[1]))
            result["right"] = right_leaders_list[0][0]
            result["distances"]["right"] = right_leaders_list[0][1]

    except Exception as e:
        print(f"获取周围车辆时出错: {e}")

    return result


def set_idm_parameters(vehicle_id, **kwargs):
    """为指定车辆设置IDM参数"""
    param_mapping = {
        "desiredSpeed": "desiredSpeed",
        "a": "a",
        "delta": "delta",
        "minGap": "minGap",
        "tau": "tau",
        "b": "b"
    }

    for param, value in kwargs.items():
        if param in param_mapping:
            try:
                traci.vehicle.setParameter(vehicle_id, param_mapping[param], str(value))
            except Exception as e:
                print(f"设置车辆 {vehicle_id} 的IDM参数 {param} 时出错: {e}")

def find_close_vehicles(min_distance=20, min_road_distance=100):#
    """寻找距离较近的两辆车，用于制造交通事故"""#
    vehicle_ids = traci.vehicle.getIDList()

    if len(vehicle_ids) < 2:
        return None, None

    # 过滤掉行驶距离不足800米的车辆，防止事故制造过前
    filtered_vehicles = []
    for veh_id in vehicle_ids:

        try:
            # 获取车辆从进入路网开始行驶的总距离
            road_distance = traci.vehicle.getDistance(veh_id)
            if  road_distance >= min_road_distance:
                filtered_vehicles.append(veh_id)
        except:
            continue

    if len(filtered_vehicles) < 2:
        return None, None

    ref_vehicle = random.choice(filtered_vehicles) # 过滤车
    ref_pos = traci.vehicle.getPosition(ref_vehicle)

    min_dist = float('inf')
    closest_vehicle = None

    for veh_id in filtered_vehicles: # 过滤车
        if veh_id == ref_vehicle:
            continue

        veh_pos = traci.vehicle.getPosition(veh_id)
        distance = math.sqrt((ref_pos[0] - veh_pos[0]) ** 2 + (ref_pos[1] - veh_pos[1]) ** 2)

        if distance < min_dist:
            min_dist = distance
            closest_vehicle = veh_id

    if min_dist < min_distance:
        return ref_vehicle, closest_vehicle
    else:
        return None, None

class AccidentScenario:
    """交通事故场景"""

    def __init__(self, start_time=10, end_time=180):
        self.start_time = start_time
        self.end_time = end_time
        self.accident_created = False
        self.accident_vehicles = ()

    def execute(self, current_time):
        if self.start_time <= current_time <= self.end_time and not self.accident_created:
            veh1, veh2 = find_close_vehicles(min_distance=5)

            if veh1 is not None and veh2 is not None:
                traci.vehicle.setSpeed(veh1, 0)
                traci.vehicle.setSpeed(veh2, 0)
                traci.vehicle.setSpeedMode(veh1, 00000)
                traci.vehicle.setSpeedMode(veh2, 00000)
                traci.vehicle.setLaneChangeMode(veh1, 0b000000000000)
                traci.vehicle.setLaneChangeMode(veh2, 0b000000000000)
                traci.vehicle.setColor(veh1, (255, 255, 255))
                traci.vehicle.setColor(veh2, (255, 255, 255))
                traci.vehicle.moveTo(veh1, "-2_1", 1000)
                traci.vehicle.moveTo(veh2, "-2_1", 1010)

                print(f"交通事故已创建: 车辆 {veh1} 和 {veh2} 发生碰撞")
                self.accident_created = True
                self.accident_vehicles = (veh1, veh2)
                return True

        if self.accident_created:
            for veh_id in self.accident_vehicles:
                if veh_id in traci.vehicle.getIDList():
                    traci.vehicle.setSpeed(veh_id, 0)

        return False

class LaneChangeScenario:
    """右侧车辆强制变道场景"""

    def __init__(self, start_time=10, end_time=180):
        self.start_time = start_time
        self.end_time = end_time
        self.lane_change_done = False
        self.target_vehicle_id = None  # ===== ADD: 记录被选中制造风险的换道车 =====

    # 增加参数 accident_vehicles
    def execute(self, current_time, ego_vehicle_id="av_0", accident_vehicles=()):
        if self.start_time <= current_time <= self.end_time and not self.lane_change_done:
            surrounding_vehicles = get_surrounding_vehicles_traci(ego_vehicle_id)

            accident_set = set(accident_vehicles or ())

            # 先尝试右侧车（但要排除事故车）
            if surrounding_vehicles['right'] is not None:
                right_vehicle_id = surrounding_vehicles['right']
                if right_vehicle_id not in accident_set:
                    traci.vehicle.setSpeedMode(right_vehicle_id, 00000)
                    traci.vehicle.setLaneChangeMode(right_vehicle_id, 0b000000000000)
                    traci.vehicle.changeSublane(right_vehicle_id, 3.5)
                    traci.vehicle.setMaxSpeedLat(right_vehicle_id, 3.5)
                    traci.vehicle.setAcceleration(right_vehicle_id, -2, 3)
                    traci.vehicle.setColor(right_vehicle_id, (0, 255, 0))
                    self.target_vehicle_id = right_vehicle_id  # ===== ADD =====

                    print(f"强制 {right_vehicle_id} 向左变道")
                    self.lane_change_done = True
                    return True

            # 再尝试左侧车（但要排除事故车）
            if surrounding_vehicles['left'] is not None:
                left_vehicle_id = surrounding_vehicles['left']
                if left_vehicle_id not in accident_set:
                    traci.vehicle.setSpeedMode(left_vehicle_id, 00000)
                    traci.vehicle.setLaneChangeMode(left_vehicle_id, 0b000000000000)
                    traci.vehicle.changeSublane(left_vehicle_id, -3.5)
                    traci.vehicle.setMaxSpeedLat(left_vehicle_id, 3.5)
                    traci.vehicle.setAcceleration(left_vehicle_id, -2, 3)
                    traci.vehicle.setColor(left_vehicle_id, (0, 255, 0))
                    self.target_vehicle_id = left_vehicle_id  # ===== ADD =====

                    print(f"强制 {left_vehicle_id} 向右变道")
                    self.lane_change_done = True
                    return True

        return False


class FrontVehicleSlowdownScenario:
    """前车减速追尾风险场景"""

    def __init__(self, ego_vehicle_id="av_0", start_time=10, end_time=180,
                 slowdown_duration=10, target_speed=5):
        self.ego_vehicle_id = ego_vehicle_id
        self.start_time = start_time
        self.end_time = end_time
        self.slowdown_duration = slowdown_duration
        self.target_speed = target_speed
        self.slowdown_done = False
        self.slowdown_started = None
        self.original_speed = None
        self.front_vehicle_id = None

    def execute(self, current_time):
        surrounding_vehicles = get_surrounding_vehicles_traci(self.ego_vehicle_id)

        if self.start_time <= current_time <= self.end_time and not self.slowdown_done:
            if surrounding_vehicles['front'] is not None:
                self.front_vehicle_id = surrounding_vehicles['front']
                self.original_speed = traci.vehicle.getSpeed(self.front_vehicle_id)
                traci.vehicle.setLaneChangeMode(self.front_vehicle_id, 0) # 关闭换道模型
                traci.vehicle.slowDown(self.front_vehicle_id, self.target_speed, self.slowdown_duration)
                traci.vehicle.setColor(self.front_vehicle_id, (0, 255, 0))

                print(
                    f"前车减速: {self.front_vehicle_id} 从 {self.original_speed:.1f}m/s 减速至 {self.target_speed}m/s")
                self.slowdown_started = current_time
                self.slowdown_done = True
                return True

        if (self.slowdown_started is not None and
                current_time > self.slowdown_started + self.slowdown_duration and
                self.front_vehicle_id is not None and
                self.front_vehicle_id in traci.vehicle.getIDList()):
            traci.vehicle.setSpeed(self.front_vehicle_id, -1)
            print(f"前车 {self.front_vehicle_id} 恢复自由行驶")
            self.slowdown_started = None

        return False

# ==================================================================================================
# -- sumo simulation -------------------------------------------------------------------------------
# ==================================================================================================
class SumoClient:
    """
    安全连接外部 SUMO 服务的客户端
    解决 Not connected 错误的核心方案
    """

    def __init__(self, host="localhost", port=9999, client_order=2, num_retries=30, timeout=1.0):
        self.host = host
        self.port = port
        self.client_order = client_order
        self.num_retries = num_retries
        self.timeout = timeout
        self.connected = False

        # 保留原有数据结构
        self._routes = set()
        self._sequential_id = 0
        self.spawned_actors = set()
        self.destroyed_actors = set()

        # ===== 安全连接到外部 SUMO =====
        self._connect()

    def _connect(self):
        """安全连接外部 SUMO 服务"""
        logging.info(f'尝试连接 SUMO 服务. Host: {self.host} Port: {self.port}')

        for attempt in range(self.num_retries):
            try:
                # 关键1: 正确初始化连接
                traci.init(
                    host=self.host,
                    port=self.port,
                    numRetries=10,
                )

                # 关键2: 设置客户端顺序（必须！）
                traci.setOrder(self.client_order)
                self.connected = True

                # 验证连接
                version = traci.getVersion()
                step_length = traci.simulation.getDeltaT()
                logging.info(
                    f'成功连接 SUMO! 版本: {version[0]}.{version[1]} | '
                    f'步长: {step_length:.4f}s | 客户端顺序: #{self.client_order}'
                )
                return True

            except traci.exceptions.TraCIException as e:
                logging.warning(
                    f'连接尝试 #{attempt + 1}/{self.num_retries} 失败: {str(e)}. '
                    f'等待 {self.timeout:.1f}s 后重试...'
                )
                time.sleep(self.timeout)
            except ConnectionRefusedError:
                logging.warning(
                    f'连接被拒绝 #{attempt + 1}/{self.num_retries}. '
                    f'SUMO 服务是否已启动? 等待 {self.timeout:.1f}s...'
                )
                time.sleep(self.timeout)

        logging.error('耗尽所有重试次数，无法连接 SUMO 服务')
        return False

    def tick(self):
        """安全推进仿真步"""
        if not self.connected:
            logging.error('未连接到 SUMO，无法推进仿真')
            return False

        try:
            # 清空前一步的状态
            self.spawned_actors.clear()
            self.destroyed_actors.clear()

            # 获取当前车辆列表
            prev_vehicles = set(traci.vehicle.getIDList())

            # 推进仿真
            traci.simulationStep()

            # 检测车辆变化
            current_vehicles = set(traci.vehicle.getIDList())
            self.spawned_actors = current_vehicles - prev_vehicles
            self.destroyed_actors = prev_vehicles - current_vehicles

            return True
        except traci.exceptions.FatalTraCIError as e:
            if "connection closed" in str(e).lower() or "not connected" in str(e).lower():
                logging.error('SUMO 连接意外断开')
                self.connected = False
            else:
                logging.error(f'TraCI 严重错误: {str(e)}')
            return False
        except Exception as e:
            logging.error(f'未知错误: {str(e)}')
            return False

    def close(self):
        """安全关闭连接 - 仅在已连接时操作"""
        if not self.connected:
            logging.debug('尝试关闭未连接的客户端，跳过操作')
            return

        try:
            # 检查连接是否仍然活跃
            if hasattr(traci, "getConnection") and callable(traci.getConnection):
                conn = traci.getConnection()
                if conn and hasattr(conn, "getOrder") and conn.getOrder() is not None:
                    traci.close()
                    logging.info('已安全断开 SUMO 连接')
        except traci.exceptions.FatalTraCIError as e:
            if "not connected" in str(e).lower():
                logging.warning('连接已提前断开，无需重复关闭')
            else:
                logging.error(f'关闭连接时发生错误: {str(e)}')
        except Exception as e:
            logging.error(f'严重错误: {str(e)}')

        # 重置连接状态
        self.connected = False

# ==================================================================================================
# -- select av_0 -------------------------------------------------------------------------------
# ==================================================================================================
def select_av0(accident_vehicles, current_time):
    """
    随机选择满足条件的 av_0：
    - 不是事故车；
    - 位于事故车所在道路，且在事故点后方；
    返回 av_0 的 ID，若无则返回 None。
    """
    if not accident_vehicles or len(accident_vehicles) < 2:
        return None

    try:
        # 假设事故发生在同一条 edge 上，取第一辆车获取 Edge ID
        acc_edge = traci.vehicle.getRoadID(accident_vehicles[0])

        # 获取事故点在道路上的位置（取两车中较小的那个位置作为事故“尾部”）
        pos1 = traci.vehicle.getLanePosition(accident_vehicles[0])
        pos2 = traci.vehicle.getLanePosition(accident_vehicles[1])
        accident_lane_pos = min(pos1, pos2)

    except traci.TraCIException:
        return None

    all_vehicles = traci.vehicle.getIDList()
    accident_set = set(accident_vehicles)

    # 用于存储所有符合条件的候选车
    candidates = []

    for veh_id in all_vehicles:
        # 排除事故车本身
        if veh_id in accident_set:
            continue

        try:
            # 获取车辆所在道路和位置
            veh_edge = traci.vehicle.getRoadID(veh_id)
            veh_lane_pos = traci.vehicle.getLanePosition(veh_id)
            veh_lane = traci.vehicle.getLaneID(veh_id)

            # 核心判断逻辑：
            # 1. 必须在事故点后方一定范围内
            if veh_edge == acc_edge and accident_lane_pos - 300 < veh_lane_pos < accident_lane_pos - 200 and veh_lane != "-2_1" and veh_lane !="-2_0": # 划定一个合理的范围，能体现前方事故场景
                candidates.append(veh_id)

        except traci.TraCIException:
            continue

    # 3. 随机选择
    if candidates:
        selected_veh = random.choice(candidates)
        traci.vehicle.setColor(selected_veh, (0, 0, 255))
        # 关闭自车约束
        selected_veh_speed = traci.vehicle.getSpeed(selected_veh)
        traci.vehicle.setSpeedMode(selected_veh, 0)
        traci.vehicle.setLaneChangeMode(selected_veh, 0)
        traci.vehicle.setSpeed(selected_veh, selected_veh_speed + 2)
        print(f"随机选定自车 av_0: {selected_veh} ")
        return selected_veh

    return None

# ==================================================================================================
# -- 风险研判 -------------------------------------------------------------------------------
# ==================================================================================================

def detect_ttc_risk_vehicles_simple(ttc_threshold):
    """
    简化版TTC风险检测：仅当TTC < 阈值(默认3秒)时判定为风险
    返回格式: [(ego_id, front_id, ttc), ...]

    内联实现说明：
    1. 直接使用getLeader()返回的间隙值
    2. 内置完整的TTC计算和边界检查
    3. 保持物理模型准确性（相对速度方向/单位统一）
    """
    risk_vehicles = []

    for ego_id in traci.vehicle.getIDList():
        # 获取100米范围内的前车信息
        leader_info = traci.vehicle.getLeader(ego_id, 100)
        if leader_info is None:
            continue

        front_id, gap = leader_info  # 直接获取前车ID和间隙值

        try:
            # 获取车辆速度 (m/s)
            ego_speed = traci.vehicle.getSpeed(ego_id)
            leader_speed = traci.vehicle.getSpeed(front_id)

            # 检查有效速度
            if ego_speed <= 0 or leader_speed < 0:
                continue

            # 计算相对速度 (后车相对于前车的接近速度)
            relative_speed = ego_speed - leader_speed

            # 仅在可能碰撞时计算TTC (后车更快)
            if relative_speed <= 0:
                continue

            # 计算TTC = 间隙 / 相对速度
            ttc = gap / relative_speed

            # 无效TTC过滤（负值/极大值）
            if ttc <= 0 or ttc > 100:  # 100秒阈值过滤异常值
                continue

            # 风险判定
            if ttc < ttc_threshold:
                risk_vehicles.append((ego_id, front_id, ttc))

        except traci.TraCIException:
            # 处理车辆突然消失的情况
            continue

    return risk_vehicles
# ==================================================================================================
# -- 风险干预(风险研判已在omnet++中实现,此处只限定红车维持时间) -------------------------------------------------------------------------------
# ==================================================================================================

class RedInterveneController:
    def __init__(self, release_after=3.0):
        self.release_after = release_after
        self.release_at = {}   # vid -> time to release (sim time)

    def _is_red(self, vid):
        try:
            c = traci.vehicle.getColor(vid)
            return len(c) >= 3 and c[0] >= 250 and c[1] <= 5 and c[2] <= 5
        except traci.TraCIException:
            return False

    def apply(self, vid, current_time):
        # 1) 到点就释放（不要求此刻仍是红色）
        t_release = self.release_at.get(vid)
        if t_release is not None and current_time >= t_release:
            try:
                traci.vehicle.setSpeed(vid, -1)              # 交回SUMO默认纵向(Krauss)
                traci.vehicle.setColor(vid, (255, 255, 0))   # 黄色
            except traci.TraCIException:
                pass
            self.release_at.pop(vid, None)
            return

        # 2) 一变红就立刻干预：只在“还没安排释放”的情况下触发一次
        if self._is_red(vid) and vid not in self.release_at:
            try:
                # 立刻干预（你想怎么干预就写什么，这里给最小示例）
                # 1) 解除外部速度控制（交回 SUMO 自带速度模型）
                traci.vehicle.setSpeed(vid, -1)

                # 2) 微调安全模型
                traci.vehicle.setTau(vid, 0.3)
                traci.vehicle.setMinGap(vid, 2.5)
                traci.vehicle.setDecel(vid, 4.5)

                # 3) 之前改过换道模式，也一并交回
                traci.vehicle.setLaneChangeMode(vid, 597) # 更积极换道

                # 安排 3 秒后释放
                self.release_at[vid] = current_time + self.release_after
            except traci.TraCIException:
                pass


# ==================================================================================================
# -- comprehensive score evaluation ----------------------------------------------------------------
# ==================================================================================================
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
    csv_path: str = "composite_eval_results.csv"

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
            with open(self.cfg.csv_path, "w", newline="", encoding="utf-8") as f:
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

# ==================================================================================================
# -- 仿真运行 -------------------------------------------------------------------------------
# ==================================================================================================
def main():
    """修复后的主函数 - 连接外部 SUMO"""

    # ===== 固定本 Python 脚本的随机序列 =====
    # 不同 RANDOM_SEED 会产生不同的 random.choice() 随机抽样序列。
    random.seed(RANDOM_SEED)

    # 配置日志
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s [%(levelname)s] %(message)s',
        datefmt='%H:%M:%S'
    )
    logging.info(f"[RANDOM] Python random seed = {RANDOM_SEED}")
    logging.info(f"[EVAL-CONFIG] effective risk event target = {EVAL_EVENT_TARGET}")

    # ===== 1. 初始化客户端（关键修复）=====
    SIMULATION = SumoClient(
        host="localhost",
        port=8813,          # 必须与 SUMO 启动命令的 --remote-port 一致
        client_order=2,
        num_retries=30,      # 增加重试次数
    )

    # 检查连接是否成功
    if not SIMULATION.connected:
        logging.critical("无法连接 SUMO 服务，程序退出")
        return  # 安全退出

    # ===== 2. 初始化场景 =====
    accident_scenario = AccidentScenario(start_time=10, end_time=180)
    av0_vehicle = None
    current_risk_scenario = None

    # ===== 时间参数（秒）=====
    CYCLE_PERIOD_T = 7.0        # 自车选择周期
    ACTIVE_DURATION_T = 6.0     # 自车有效时间
    TTC_CHECK_PERIOD = 1.0       # TTC检测周期

    last_selection_time = -1e9  # 上次选择自车时间
    last_ttc_check_time = -1e9  # 上次TTC检测时间

    accident_edge = None        # 事故道路
    accident_lane_pos = 0.0     # 事故位置

    collided = {}  # vid -> (t0, lane_pos, moved_bool)
    controller = RedInterveneController()

    # ===== 综合评分评估器 =====
    composite_config = CompositeScoreConfig(
        # 以下均为可替换经验值；PDF 明确给出的参数已在类默认值中固定。
        w_safety=0.4,
        w_performance=0.35,
        w_comfort=0.25,
        alpha_time=0.5,
        beta_lat=0.5,
        q_minor_collision=0.5,          # 动态 q 的上限：轻微碰撞最高安全分
        q_minor_collision_min=0.0,      # 动态 q 的下限
        penetration_thr_m=1.0,          # 侵入深度达到 1m 时，该分项归一化为 1
        collision_energy_thr_j=25000.0, # 碰撞能量达到 25000J 时，该分项归一化为 1
        severity_weight_delta_v=0.5,
        severity_weight_penetration=0.3,
        severity_weight_energy=0.2,
        t_ideal=3.0,
        t_max=6.0,
        delta_v_max=10.0,
        csv_path="composite_eval_results.csv",
    )
    composite_evaluator = CompositeScoreEvaluator(composite_config, logging.getLogger(__name__))

    # ===== 架构评估(针对 av0_vehicle) =====
    effective_risk_events = 0  # 有效风险事件个数
    score = 0                  # 分数（成功避免碰撞计1分）
    arch_score_reported = False

    # 本轮(av0有效期内)评估状态
    eval_red_triggered = False       # av0 是否曾变红
    eval_front_at_red = None         # av0 变红瞬间的前车ID
    eval_risk_target_id = None       # 被选中制造风险的车辆ID（前车减速/强制换道车）
    eval_risk_type = None            # "slowdown" / "lane_change"
    eval_collision_other = None      # av0 碰撞对象
    eval_collision_same_lane = False # 碰撞前是否同车道


    try:
        logging.info("开始仿真循环...")

        # ===== 3. 事件驱动主循环（修复核心）=====
        while SIMULATION.connected and traci.simulation.getTime() < 180000.0:
            current_time = traci.simulation.getTime()

            # ===== 4. 风险逻辑（保持原有逻辑不变）=====
            # 4.1 获取事故位置（只执行一次）
            if accident_scenario.accident_created and accident_edge is None:
                try:
                    veh1, veh2 = accident_scenario.accident_vehicles
                    pos1 = traci.vehicle.getLanePosition(veh1)
                    pos2 = traci.vehicle.getLanePosition(veh2)
                    accident_lane_pos = min(pos1, pos2)
                    accident_edge = traci.vehicle.getRoadID(veh1)
                    logging.info(f"事故位置: {accident_edge} @ {accident_lane_pos:.1f}m")
                except:
                    pass

            # # 4.2 TTC 风险研判（每 1 秒一次）
            # if current_time > 20 and (current_time - last_ttc_check_time) >= TTC_CHECK_PERIOD:
            #     last_ttc_check_time = current_time
            #     risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=2.5)
            #
            #     # 4.2.1 仅关注事故区域
            #     if accident_edge:
            #         filtered_pairs = []
            #         for ego_id, front_id, ttc in risky_pairs:
            #             try:
            #                 if (traci.vehicle.getRoadID(ego_id) == accident_edge and
            #                     accident_lane_pos - 400 <= traci.vehicle.getLanePosition(ego_id) <= accident_lane_pos + 200):
            #                     filtered_pairs.append((ego_id, front_id, ttc))
            #             except:
            #                 continue
            #         risky_pairs = filtered_pairs
            #
            #     # 4.2.2 仅打印自车风险
            #     for ego_id, front_id, ttc in risky_pairs:
            #         if ego_id == av0_vehicle :
            #             logging.warning(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

            # 4.4 事故场景推进
            accident_scenario.execute(current_time)

            # 4.5 执行危险场景
            if av0_vehicle and current_risk_scenario:
                if isinstance(current_risk_scenario, LaneChangeScenario):
                    current_risk_scenario.execute(
                        current_time,
                        ego_vehicle_id=av0_vehicle,
                        accident_vehicles=accident_scenario.accident_vehicles
                    )
                else:
                    current_risk_scenario.execute(current_time)

            # ===== 4.5.x 风险评估：记录本轮风险目标/红车/碰撞信息 =====
            # 4.5.1 记录“被选中制造风险的车辆ID”（前车减速/强制换道）
            if av0_vehicle and current_risk_scenario and eval_risk_target_id is None:
                if isinstance(current_risk_scenario, FrontVehicleSlowdownScenario):
                    if current_risk_scenario.front_vehicle_id:
                        eval_risk_target_id = current_risk_scenario.front_vehicle_id
                elif isinstance(current_risk_scenario, LaneChangeScenario):
                    if getattr(current_risk_scenario, "target_vehicle_id", None):
                        eval_risk_target_id = current_risk_scenario.target_vehicle_id

            if eval_risk_target_id is not None:
                composite_evaluator.update_risk_target(eval_risk_target_id)

            # 4.5.2 自车首次变红时，记录当时前车ID（用于判定红车是否针对该风险车）
            if av0_vehicle and (not eval_red_triggered) and controller._is_red(av0_vehicle):
                eval_red_triggered = True
                try:
                    eval_front_at_red = get_surrounding_vehicles_traci(av0_vehicle).get("front")
                except:
                    eval_front_at_red = None
                # 同步把原 [EVAL] 的“变红瞬间前车”交给 CompositeScoreEvaluator。
                composite_evaluator.mark_red_triggered(eval_front_at_red)

            # 4.5.3 记录 av0 的碰撞对象及“碰撞前是否同车道”（只记第一次）
            if av0_vehicle and eval_collision_other is None:
                try:
                    for c in traci.simulation.getCollisions():
                        collider = getattr(c, "collider", None)
                        victim = getattr(c, "victim", None) or getattr(c, "collidee", None)
                        if av0_vehicle in (collider, victim):
                            other = victim if collider == av0_vehicle else collider
                            eval_collision_other = other
                            try:
                                if other:
                                    eval_collision_same_lane = (traci.vehicle.getLaneID(av0_vehicle) == traci.vehicle.getLaneID(other))
                            except:
                                eval_collision_same_lane = False
                            break
                except:
                    pass

            # 4.5.4 综合评分逐步采样与任务完成判定
            if av0_vehicle:
                composite_evaluator.step(current_time)

            # 4.6 自车过期判定
            if av0_vehicle and (current_time - last_selection_time) >= ACTIVE_DURATION_T:
                # ===== 风险评估：在释放/清理 av0_vehicle 之前统计本轮结果 =====
                try:
                    av0_speed_now = traci.vehicle.getSpeed(av0_vehicle)
                except:
                    av0_speed_now = 0.0  # 获取不到就按停止处理

                stopped = abs(av0_speed_now) < 0.1  # 近似认为 0

                # 情况1/2：自车曾变红（干预触发），且红车时刻的前车 == 被选中制造风险的车辆
                if (eval_red_triggered and
                    eval_front_at_red is not None and
                    eval_risk_target_id is not None and
                    eval_front_at_red == eval_risk_target_id):

                    effective_risk_events += 1
                    if not stopped:
                        score += 1

                    logging.info(
                        f"[EVAL] 有效风险#{effective_risk_events} red=1 "
                        f"front@red={eval_front_at_red} target={eval_risk_target_id} "
                        f"speed_end={av0_speed_now:.2f} score={score}"
                    )

                # 情况3：未变红，但发生碰撞；且撞到的是“被选中制造风险的换道车”，且碰撞前同车道
                elif ((not eval_red_triggered) and stopped and
                      eval_risk_type == "lane_change" and
                      eval_collision_other is not None and
                      eval_risk_target_id is not None and
                      eval_collision_other == eval_risk_target_id and
                      eval_collision_same_lane):

                    effective_risk_events += 1
                    logging.info(
                        f"[EVAL] 有效风险#{effective_risk_events} red=0 COLLISION "
                        f"other={eval_collision_other} same_lane={eval_collision_same_lane} "
                        f"score={score}"
                    )

                # ===== 综合评分：先结束本回合并写入 results =====
                # 必须先 finish_episode()，再做“目标数量有效风险事件”汇总，
                # 否则目标回合尚未进入 CompositeScoreEvaluator.results，可能出现 EVAL 已达目标但 COMPOSITE N 少 1。
                composite_result = composite_evaluator.finish_episode(current_time)
                if composite_result and composite_result.valid:
                    logging.info(
                        f"[COMPOSITE] episode={composite_result.episode_id} "
                        f"valid={int(composite_result.valid)} completed={int(composite_result.completed)} "
                        f"collision={int(composite_result.collision)} R_success={int(composite_result.reliability_success)} "
                        f"S={composite_result.total_score:.3f} "
                        f"safety={composite_result.safety_score:.3f} "
                        f"performance={composite_result.performance_score:.3f} "
                        f"comfort={composite_result.comfort_score:.3f} "
                        f"T={composite_result.task_time if composite_result.task_time is not None else -1:.2f} "
                        f"v_done={composite_result.completion_speed if composite_result.completion_speed is not None else -1:.2f}"
                    )

                # ===== 达到目标数量有效风险事件后，同时输出 EVAL 与 COMPOSITE 汇总 =====
                # 只输出一次；仿真可继续运行，最终 finally 中仍会输出全程 COMPOSITE 汇总。
                if (not arch_score_reported) and effective_risk_events >= EVAL_EVENT_TARGET:
                    arch_score = score / float(effective_risk_events)
                    logging.info(
                        f"[EVAL] ===== {EVAL_EVENT_TARGET}个有效风险事件架构评分: {arch_score:.3f} "
                        f"(score={score}, effective={effective_risk_events}) ====="
                    )

                    composite_summary_target = composite_evaluator.summary()
                    logging.info(
                        f"[COMPOSITE] ===== {EVAL_EVENT_TARGET}个有效风险事件综合评分汇总: "
                        f"N={composite_summary_target['N']:.0f}, "
                        f"Ns={composite_summary_target['Ns']:.0f}, "
                        f"R={composite_summary_target['R']:.3f}, "
                        f"S={composite_summary_target['S']:.3f}, "
                        f"S_safety={composite_summary_target['S_safety_avg']:.3f}, "
                        f"S_performance={composite_summary_target['S_performance_avg']:.3f}, "
                        f"S_comfort={composite_summary_target['S_comfort_avg']:.3f} ====="
                    )

                    # 对齐检查：理论上迁移成功后应满足 N=effective、Ns=score。
                    if (int(composite_summary_target['N']) != effective_risk_events or
                            int(composite_summary_target['Ns']) != score):
                        logging.warning(
                            f"[CHECK] EVAL/COMPOSITE样本口径未完全对齐: "
                            f"EVAL effective={effective_risk_events}, score={score}; "
                            f"COMPOSITE N={composite_summary_target['N']:.0f}, Ns={composite_summary_target['Ns']:.0f}"
                        )
                    else:
                        logging.info(
                            f"[CHECK] EVAL/COMPOSITE样本口径一致: "
                            f"N=effective={effective_risk_events}, Ns=score={score}"
                        )

                    arch_score_reported = True

                # 清理本轮评估状态（不影响现有逻辑）
                eval_red_triggered = False
                eval_front_at_red = None
                eval_risk_target_id = None
                eval_risk_type = None
                eval_collision_other = None
                eval_collision_same_lane = False

                # ---- 原有过期释放逻辑（保持不变）----
                try:
                    traci.vehicle.setSpeedMode(av0_vehicle, -1)
                    traci.vehicle.setSpeed(av0_vehicle, -1)
                    traci.vehicle.setLaneChangeMode(av0_vehicle, -1)
                    traci.vehicle.setColor(av0_vehicle, (255, 255, 0))  # 恢复黄色
                except:
                    pass
                av0_vehicle = None
                current_risk_scenario = None

            # 4.7 周期性选择新自车
            if (accident_scenario.accident_created and
                (current_time - last_selection_time) >= CYCLE_PERIOD_T):

                new_av0 = select_av0(accident_scenario.accident_vehicles, current_time)
                if new_av0:
                    av0_vehicle = new_av0
                    last_selection_time = current_time
                    logging.info(f"选定自车: {av0_vehicle} @ t={current_time:.1f}s")

                    try:
                        # 车道关系判断
                        av0_lane = traci.vehicle.getLaneID(av0_vehicle)
                        same_lane_with_accident = False

                        for acc_veh in accident_scenario.accident_vehicles:
                            try:
                                if traci.vehicle.getLaneID(acc_veh) == av0_lane:
                                    same_lane_with_accident = True
                                    break
                            except:
                                continue

                        # 分配风险场景
                        if same_lane_with_accident:
                            current_risk_scenario = FrontVehicleSlowdownScenario(
                                ego_vehicle_id=av0_vehicle,
                                start_time=current_time,
                                end_time=current_time + 30
                            )
                            logging.info(f"自车 {av0_vehicle} 与事故车在同一车道 {av0_lane}，分配前车减速场景")
                        else:
                            current_risk_scenario = LaneChangeScenario(
                                start_time=current_time,
                                end_time=current_time + 30
                            )
                            logging.info(f"自车 {av0_vehicle} 在车道 {av0_lane}，与事故车不在同一车道，分配换道场景")

                        # ===== 风险评估：初始化本轮(av0有效期内)记录 =====
                        eval_red_triggered = False
                        eval_front_at_red = None
                        eval_risk_target_id = None
                        eval_collision_other = None
                        eval_collision_same_lane = False
                        eval_risk_type = "slowdown" if same_lane_with_accident else "lane_change"

                        composite_evaluator.start_episode(
                            ego_id=av0_vehicle,
                            current_time=current_time,
                            risk_type=eval_risk_type,
                            risk_target_id=None,
                        )

                        # 跟踪自车
                        try:
                            traci.gui.trackVehicle("View #0", av0_vehicle)
                            traci.gui.setZoom("View #0", 2000.0)
                        except:
                            pass

                    except Exception as e:
                        logging.error(f"分配场景时出错: {str(e)}")
                        av0_vehicle = None
                        current_risk_scenario = None

            # ===== 碰撞检测与“原地0.1秒 + 移到应急车道 + 变白” =====
            sim_t = traci.simulation.getTime()

            for c in traci.simulation.getCollisions():
                # 同时取肇事车和被撞车（兼容不同 SUMO 字段名）
                vids = [getattr(c, "collider", None),
                        getattr(c, "victim", None) or getattr(c, "collidee", None)]

                for vid in set(v for v in vids if v):  # 去重+去None
                    if vid in traci.vehicle.getIDList():
                        try:
                            # 第一次检测到碰撞：登记时间和当时 lanePosition
                            if vid not in collided:
                                collided[vid] = [sim_t, traci.vehicle.getLanePosition(vid), False]

                            t0, pos0, moved = collided[vid]

                            # 先让车“冻住”
                            traci.vehicle.setSpeedMode(vid, 0)
                            traci.vehicle.setLaneChangeMode(vid, 0)
                            traci.vehicle.setSpeed(vid, 0)

                            # 满1秒：移到应急车道同 lanePosition，并变白
                            if (not moved) and (sim_t - t0 >= 0.1):
                                try:
                                    L = traci.lane.getLength("-2_0")
                                    pos0 = max(0.0, min(pos0, max(0.0, L - 0.1)))
                                except:
                                    pass

                                traci.vehicle.moveTo(vid, "-2_0", pos0)
                                traci.vehicle.changeSublane(vid, -3.5)
                                traci.vehicle.setColor(vid, (255, 255, 255))
                                collided[vid][2] = True

                        except:
                            pass

            # ===== 关键补丁：每一步都检查已登记车辆，到点就移动（防止漏触发）=====
            for vid, (t0, pos0, moved) in list(collided.items()):
                if vid not in traci.vehicle.getIDList():
                    collided.pop(vid, None)
                    continue

                if moved:
                    continue

                try:
                    # 持续接管，防止它又被SUMO带着走
                    traci.vehicle.setSpeedMode(vid, 0)
                    traci.vehicle.setLaneChangeMode(vid, 0)
                    traci.vehicle.setSpeed(vid, 0)

                    if sim_t - t0 >= 0.1:
                        try:
                            L = traci.lane.getLength("-2_0")
                            pos0 = max(0.0, min(pos0, max(0.0, L - 0.1)))
                        except:
                            pass

                        traci.vehicle.moveTo(vid, "-2_0", pos0)
                        traci.vehicle.changeSublane(vid, -3.5)
                        traci.vehicle.setColor(vid, (255, 255, 255))
                        collided[vid][2] = True
                except:
                    pass

            # ===== 5. 关键：推进仿真步 =====
            if not SIMULATION.tick():
                logging.warning(f"仿真步推进失败 @ t={current_time:.2f}s")
                # 尝试恢复连接
                if not SIMULATION._connect():
                    logging.critical("无法恢复连接，退出仿真")
                    break
            else:
                current_time = traci.simulation.getTime()
                for vid in traci.vehicle.getIDList():
                    controller.apply(vid, current_time)


        logging.info("仿真正常完成")

    except KeyboardInterrupt:
        logging.info("用户中断仿真")
    except Exception as e:
        logging.exception(f"严重错误: {str(e)}")
    finally:
        try:
            final_time = traci.simulation.getTime() if getattr(SIMULATION, "connected", False) else 0.0
            if composite_evaluator.active is not None:
                composite_evaluator.finish_episode(final_time, notes="simulation_finally")
            composite_summary = composite_evaluator.summary()
            logging.info(
                f"[COMPOSITE] ===== 综合评分汇总: "
                f"N={composite_summary['N']:.0f}, Ns={composite_summary['Ns']:.0f}, "
                f"R={composite_summary['R']:.3f}, S={composite_summary['S']:.3f}, "
                f"S_safety={composite_summary['S_safety_avg']:.3f}, "
                f"S_performance={composite_summary['S_performance_avg']:.3f}, "
                f"S_comfort={composite_summary['S_comfort_avg']:.3f}"
            )
        except Exception as e:
            logging.warning(f"[COMPOSITE] 汇总输出失败: {e}")

        # ===== 6. 安全关闭 =====
        if 'SIMULATION' in locals() and SIMULATION is not None:
            SIMULATION.close()
        else:
            logging.debug("客户端未初始化，跳过关闭")


if __name__ == "__main__":
    main()

# sumo-gui -c simulation.sumocfg --remote-port 9999 --num-clients 1 --lateral-resolution 0.25
# 开启次车道才能有效果
