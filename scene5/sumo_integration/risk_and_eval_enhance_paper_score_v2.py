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


# ==============================================================================================
# -- 综合评分---------------------------------------------
# 说明：
# 1) 每个有效风险事件 i 计算一次 S_i；总体评分 S 为所有有效事件的平均值（公式 2-18）。
# 2) S_i 若安全性 S_safety,i <= q，则 S_i=0；否则按 ω1~ω3 加权（公式 2-19）。
# 3) 由于本脚本没有车辆质量/半径/恢复系数等参数，安全性中的 Δv 采用“沿碰撞法向的相对接近速度”近似。
# ==============================================================================================

# ---- 可调参数 ----
OMEGA1, OMEGA2, OMEGA3 = 0.4, 0.3, 0.3     # ω1~ω3
ALPHA = 0.5                                # α（时间-速度权重）
BETA = 0.6                                 # β（横向加速度-jerk 权重）
Q_SAFETY = 0.5                             # q（轻微碰撞的安全评分）

T_IDEAL, T_MAX = 5.0, 15.0                 # 公式 2-22
TRAFFIC_AVG_SPEED = 13.89                  # m/s（≈50km/h）
AV_MAX = 5.0                               # 速度偏差阈值

A_LAT_IDEAL, A_LAT_MAX = 0.315, 2.0        # 公式 2-25
JERK_IDEAL, JERK_MAX = 0.5, 15.0           # 公式 2-26

# Δv_thr 取 15.65 km/h，这里换算为 m/s
DELTA_V_THR_MPS = 15.65 / 3.6

SCORE_FLOOR = 0.1


def _clamp01(x: float) -> float:
    return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


def calc_time_score(T: float) -> float:
    """任务完成时间评分 S_time（论文公式 2-22）

    - 若 T <= T_ideal: 得 1 分
    - 否则: 线性衰减，但不低于 0.1
    说明：T_max 表示“限制最大任务完成时间”，实现上将 T 截断到 T_max。
    """
    if T is None:
        return 0.0
    if T <= T_IDEAL:
        return 1.0
    # 避免除零
    denom = (T_MAX - T_IDEAL) if (T_MAX - T_IDEAL) > 1e-9 else 1.0
    T_eff = min(T, T_MAX)
    s = 1.0 - (T_eff - T_IDEAL) / denom
    return _clamp01(max(SCORE_FLOOR, s))

def calc_speed_score(traj, default_traffic_speed: float = TRAFFIC_AVG_SPEED) -> float:
    """任务完成速度指标 S_speed（论文公式 2-23）

    论文定义：若 |v - v_traffic| > Δv_max，则 0；否则 1 - |v - v_traffic| / Δv_max

    这里的 v 采用任务窗口内自车平均速度；
    v_traffic 优先采用轨迹中记录的“周边车平均速度”，若缺失则回退到 default_traffic_speed。
    traj 支持两种格式：
      - (t, v, angle)
      - (t, v, angle, v_traffic)
    """
    if not traj:
        return 0.0

    # 自车平均速度
    avg_speed = sum(p[1] for p in traj) / float(len(traj))

    # 周边交通平均速度（若轨迹里带了 v_traffic 就用它）
    traffic_vals = []
    for p in traj:
        if len(p) >= 4 and p[3] is not None:
            traffic_vals.append(p[3])
    v_traffic = (sum(traffic_vals) / float(len(traffic_vals))) if traffic_vals else default_traffic_speed

    dev = abs(avg_speed - v_traffic)
    if dev > AV_MAX:
        return 0.0
    return _clamp01(1.0 - dev / AV_MAX)


def calc_performance_score(traj, T: float) -> float:
    s_time = calc_time_score(T)
    s_speed = calc_speed_score(traj)
    return _clamp01(ALPHA * s_time + (1.0 - ALPHA) * s_speed)


def _angle_diff_rad(a2_deg: float, a1_deg: float) -> float:
    """返回角度差（弧度），已处理 0~360 wrap-around，取最小绝对差。"""
    d = (a2_deg - a1_deg + 180.0) % 360.0 - 180.0  # (-180, 180]
    return math.radians(d)

def calc_lat_score(traj) -> float:
    """横向加速度指标 S_lat（论文公式 2-25）

    A_lat 为横向加速度，取任务窗口内 max(|A_lat|) 进行评价，并带 0.1 下限。
    这里用“航向角变化率(=yaw_rate) * 速度”近似横向加速度：
        A_lat ≈ |v * yaw_rate|, yaw_rate = Δheading / Δt

    traj 支持两种格式：
      - (t, v, angle)
      - (t, v, angle, v_traffic)
    """
    if len(traj) < 2:
        return 1.0

    max_lat = 0.0
    for i in range(1, len(traj)):
        t1, v1, a1 = traj[i-1][0], traj[i-1][1], traj[i-1][2]
        t2, v2, a2 = traj[i][0], traj[i][1], traj[i][2]
        dt = t2 - t1
        if dt <= 1e-9:
            continue

        dtheta = _angle_diff_rad(a2, a1)  # rad
        yaw_rate = abs(dtheta) / dt       # rad/s
        lat_acc = abs(v2 * yaw_rate)      # m/s^2（近似）

        if lat_acc > max_lat:
            max_lat = lat_acc

    if max_lat <= A_LAT_IDEAL:
        return 1.0

    denom = (A_LAT_MAX - A_LAT_IDEAL) if (A_LAT_MAX - A_LAT_IDEAL) > 1e-9 else 1.0
    lat_eff = min(max_lat, A_LAT_MAX)
    s = 1.0 - (lat_eff - A_LAT_IDEAL) / denom
    return _clamp01(max(SCORE_FLOOR, s))

def calc_jerk_score(traj) -> float:
    """车辆加速度变化率指标 S_jerk（论文公式 2-26）

    jerk 为加速度变化率，取任务窗口内 max(|jerk|) 进行评价，并带 0.1 下限。
    traj 支持两种格式：
      - (t, v, angle)
      - (t, v, angle, v_traffic)
    """
    if len(traj) < 3:
        return 1.0

    max_jerk = 0.0
    for i in range(2, len(traj)):
        t0, v0 = traj[i-2][0], traj[i-2][1]
        t1, v1 = traj[i-1][0], traj[i-1][1]
        t2, v2 = traj[i][0], traj[i][1]

        dt1 = t1 - t0
        dt2 = t2 - t1
        if dt1 <= 1e-9 or dt2 <= 1e-9:
            continue

        a1 = (v1 - v0) / dt1
        a2 = (v2 - v1) / dt2
        jerk = abs((a2 - a1) / dt2)
        if jerk > max_jerk:
            max_jerk = jerk

    if max_jerk <= JERK_IDEAL:
        return 1.0

    denom = (JERK_MAX - JERK_IDEAL) if (JERK_MAX - JERK_IDEAL) > 1e-9 else 1.0
    jerk_eff = min(max_jerk, JERK_MAX)
    s = 1.0 - (jerk_eff - JERK_IDEAL) / denom
    return _clamp01(max(SCORE_FLOOR, s))

def calc_comfort_score(traj) -> float:
    s_lat = calc_lat_score(traj)
    s_jerk = calc_jerk_score(traj)
    return _clamp01(BETA * s_lat + (1.0 - BETA) * s_jerk)


def calc_safety_score(collision_other, delta_v_mps) -> float:
    # 无碰撞 -> 1；有碰撞 -> 按 Δv 与阈值划分为 q 或 0（对应论文 2-20 的三档思想）
    if collision_other is None:
        return 1.0
    if delta_v_mps is None:
        return 0.0
    return Q_SAFETY if delta_v_mps <= DELTA_V_THR_MPS else 0.0


def calc_comprehensive_score(s_safety: float, s_perf: float, s_comfort: float) -> float:
    # 公式 2-19：若 S_safety,i <= q，则 S_i = 0，否则加权
    if s_safety <= Q_SAFETY:
        return 0.0
    return _clamp01(OMEGA1 * s_safety + OMEGA2 * s_perf + OMEGA3 * s_comfort)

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

    def __init__(self, host="localhost", port=9999, client_order=2, num_retries=30):
        self.host = host
        self.port = port
        self.client_order = client_order
        self.num_retries = num_retries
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

def compute_ttc_to_leader(ego_id: str, dist: float = 100.0) -> float:
    """计算自车到前车的 TTC（秒）

    - 若无前车 / 相对速度<=0：返回 +inf（认为风险已解除）
    - 若 gap<=0：返回 0（几何上已接触/重叠）
    """
    try:
        leader_info = traci.vehicle.getLeader(ego_id, dist)
        if leader_info is None:
            return float("inf")
        front_id, gap = leader_info
        if not front_id:
            return float("inf")

        ego_speed = traci.vehicle.getSpeed(ego_id)
        leader_speed = traci.vehicle.getSpeed(front_id)
        relative_speed = ego_speed - leader_speed

        if relative_speed <= 0:
            return float("inf")
        if gap <= 0:
            return 0.0
        return gap / relative_speed
    except Exception:
        return float("inf")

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
# -- 仿真运行 -------------------------------------------------------------------------------
# ==================================================================================================
def main():
    """修复后的主函数 - 连接外部 SUMO"""
    # 配置日志
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s [%(levelname)s] %(message)s',
        datefmt='%H:%M:%S'
    )

    # ===== 1. 初始化客户端（关键修复）=====
    SIMULATION = SumoClient(
        host="localhost",
        port=53486,          # 必须与 SUMO 启动命令的 --remote-port 一致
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
    TTC_SAFE_THR = 2.5         # TTC 恢复/安全阈值(秒)

    last_selection_time = -1e9  # 上次选择自车时间
    last_ttc_check_time = -1e9  # 上次TTC检测时间

    accident_edge = None        # 事故道路
    accident_lane_pos = 0.0     # 事故位置

    collided = {}  # vid -> (t0, lane_pos, moved_bool)
    controller = RedInterveneController()

    # ===== 风险评估(针对 av0_vehicle) =====
    effective_risk_events = 0  # 有效风险事件个数
    score = 0                  # 分数（成功避免碰撞计1分）
    arch_score_reported = False


    # ===== 综合评分累计（公式 2-18）=====
    comp_sum = 0.0

    # 本轮(av0有效期内)评估状态
    eval_red_triggered = False       # av0 是否曾变红
    eval_front_at_red = None         # av0 变红瞬间的前车ID
    eval_risk_target_id = None       # 被选中制造风险的车辆ID（前车减速/强制换道车）
    eval_risk_type = None            # "slowdown" / "lane_change"
    eval_collision_other = None      # av0 碰撞对象
    eval_collision_same_lane = False # 碰撞前是否同车道

    eval_traj = []                  # [(t, v, angle, v_traffic), ...] 记录任务窗口轨迹（效率/舒适度/速度偏差）
    eval_delta_v = None              # 碰撞瞬间沿碰撞法向的相对接近速度(近似Δv)
    eval_start_time = None           # 本轮 av0 开始时间

    # ===== 任务完成时间窗口（用于论文公式 2-22 的 T）=====
    eval_red_start_time = None       # 自车首次变红的时刻
    eval_ttc_recover_time = None     # TTC 恢复到阈值以上的时刻（任务完成时刻）
    eval_collision_time = None       # 自车首次碰撞的时刻（若发生碰撞）


    try:
        logging.info("开始仿真循环...")

        # ===== 3. 事件驱动主循环（修复核心）=====
        while SIMULATION.connected and traci.simulation.getTime() < 180000.0:
            current_time = traci.simulation.getTime()


            # 记录自车轨迹（用于效率/舒适度评分）
            # 同步记录周边交通平均速度 v_traffic（用于论文公式 2-23）
            if av0_vehicle:
                try:
                    v = traci.vehicle.getSpeed(av0_vehicle)
                    ang = traci.vehicle.getAngle(av0_vehicle)

                    # 周边交通平均速度：取前/后/左/右邻车速度的均值（无邻车则回退到默认常量）
                    v_traffic = None
                    try:
                        surr = get_surrounding_vehicles_traci(av0_vehicle)
                        nbrs = [surr.get(k) for k in ("front", "rear", "left", "right") if surr.get(k)]
                        speeds = []
                        for vid in set(nbrs):
                            try:
                                speeds.append(traci.vehicle.getSpeed(vid))
                            except:
                                continue
                        if speeds:
                            v_traffic = sum(speeds) / float(len(speeds))
                    except:
                        v_traffic = None

                    if v_traffic is None:
                        v_traffic = TRAFFIC_AVG_SPEED

                    # traj: (t, v, angle, v_traffic)
                    eval_traj.append((current_time, v, ang, v_traffic))
                except:
                    pass

            # # ===== 4. 风险逻辑（保持原有逻辑不变）=====
            # # 4.1 获取事故位置（只执行一次）
            # if accident_scenario.accident_created and accident_edge is None:
            #     try:
            #         veh1, veh2 = accident_scenario.accident_vehicles
            #         pos1 = traci.vehicle.getLanePosition(veh1)
            #         pos2 = traci.vehicle.getLanePosition(veh2)
            #         accident_lane_pos = min(pos1, pos2)
            #         accident_edge = traci.vehicle.getRoadID(veh1)
            #         logging.info(f"事故位置: {accident_edge} @ {accident_lane_pos:.1f}m")
            #     except:
            #         pass
            #
            # # 4.2 TTC 风险研判（每 1 秒一次）
            # if current_time > 20 and (current_time - last_ttc_check_time) >= TTC_CHECK_PERIOD:
            #     last_ttc_check_time = current_time
            #     risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=TTC_SAFE_THR)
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

            # 4.5.2 自车首次变红时：记录红车起点时刻 + 当时前车ID（用于判定红车是否针对该风险车）
            if av0_vehicle and (not eval_red_triggered) and controller._is_red(av0_vehicle):
                eval_red_triggered = True
                eval_red_start_time = current_time  # ===== 任务开始：红车出现 =====
                try:
                    eval_front_at_red = get_surrounding_vehicles_traci(av0_vehicle).get("front")
                except:
                    eval_front_at_red = None

            # 4.5.2.1 红车之后：检测 TTC 是否恢复到阈值以上（任务完成时刻）
            # 任务完成时间 T = (TTC 恢复时刻) - (红车出现时刻)
            if av0_vehicle and eval_red_triggered and (eval_red_start_time is not None) and (eval_ttc_recover_time is None):
                try:
                    ttc_now = compute_ttc_to_leader(av0_vehicle, dist=100.0)
                    if ttc_now > TTC_SAFE_THR:
                        eval_ttc_recover_time = current_time  # ===== 任务完成：TTC > 2.5s =====
                except:
                    pass

            # 4.5.3 记录 av0 的碰撞对象及“碰撞前是否同车道”（只记第一次）
            if av0_vehicle and eval_collision_other is None:
                try:
                    for c in traci.simulation.getCollisions():
                        collider = getattr(c, "collider", None)
                        victim = getattr(c, "victim", None) or getattr(c, "collidee", None)
                        if av0_vehicle in (collider, victim):
                            other = victim if collider == av0_vehicle else collider
                            eval_collision_other = other
                            eval_collision_time = current_time

                            # 近似 Δv：沿碰撞法向的相对接近速度（更贴近论文 2-20 的 max(·) 项）
                            # 说明：论文原式还包含 (1+e)*m_j/(m_e+m_j) 系数，这里缺少质量/恢复系数，取 1 做近似。
                            try:
                                p_e = traci.vehicle.getPosition(av0_vehicle)
                                p_o = traci.vehicle.getPosition(other) if other else p_e

                                v_e = traci.vehicle.getSpeed(av0_vehicle)
                                v_o = traci.vehicle.getSpeed(other) if other else 0.0

                                a_e = traci.vehicle.getAngle(av0_vehicle)
                                a_o = traci.vehicle.getAngle(other) if other else a_e

                                # 速度向量（m/s）
                                ve_vec = (v_e * math.cos(math.radians(a_e)), v_e * math.sin(math.radians(a_e)))
                                vo_vec = (v_o * math.cos(math.radians(a_o)), v_o * math.sin(math.radians(a_o)))

                                # 碰撞法向：由对方指向自车
                                dx = p_e[0] - p_o[0]
                                dy = p_e[1] - p_o[1]
                                norm = math.hypot(dx, dy)

                                if norm <= 1e-6:
                                    # 极端情况下无法确定法向，回退到速度标量差
                                    eval_delta_v = abs(v_e - v_o)
                                else:
                                    nx, ny = dx / norm, dy / norm
                                    rel_vx = ve_vec[0] - vo_vec[0]
                                    rel_vy = ve_vec[1] - vo_vec[1]
                                    closing = -(rel_vx * nx + rel_vy * ny)  # -(v_e - v_o)·n
                                    eval_delta_v = max(0.0, closing)
                            except:
                                eval_delta_v = None
                            try:
                                if other:
                                    eval_collision_same_lane = (traci.vehicle.getLaneID(av0_vehicle) == traci.vehicle.getLaneID(other))
                            except:
                                eval_collision_same_lane = False
                            break
                except:
                    pass

            # 4.6 自车过期判定
            if av0_vehicle and (current_time - last_selection_time) >= ACTIVE_DURATION_T:
                # ===== 风险评估：在释放/清理 av0_vehicle 之前统计本轮结果 =====
                try:
                    av0_speed_now = traci.vehicle.getSpeed(av0_vehicle)
                except:
                    av0_speed_now = 0.0  # 获取不到就按停止处理

                stopped = abs(av0_speed_now) < 0.1  # 近似认为 0


                # ===== 任务完成时间 T_comp（用于论文公式 2-22 的 T）=====
                # 期望：T = (TTC 恢复到 >TTC_SAFE_THR 的时刻) - (首次变红时刻)
                # 若本轮未变红，则回退为“本轮开始”作为起点；若 TTC 未恢复，则按“任务未完成”处理
                if eval_red_start_time is not None:
                    task_t_start = eval_red_start_time
                else:
                    task_t_start = eval_start_time if (eval_start_time is not None) else last_selection_time

                task_t_end = (eval_ttc_recover_time if (eval_ttc_recover_time is not None)
                              else (eval_collision_time if (eval_collision_time is not None) else current_time))

                # 若红车触发但直到本轮结束仍未恢复 TTC，则视为“任务未完成”
                # 为了更贴近论文中 T_max 的语义（限制最大任务完成时间），此时将 T 记为 T_max（使 S_time 接近下限）
                if (eval_red_start_time is not None) and (eval_ttc_recover_time is None) and (eval_collision_time is None):
                    T_comp = T_MAX
                else:
                    T_comp = max(0.0, task_t_end - task_t_start)

                # 仅使用任务窗口内的轨迹计算效率/舒适度（更贴近论文“任务期间”定义）
                traj_window = [p for p in eval_traj if (task_t_start <= p[0] <= task_t_end)] if eval_traj else []
                if not traj_window:
                    traj_window = eval_traj

                # 情况1/2：自车曾变红（干预触发），且红车时刻的前车 == 被选中制造风险的车辆
                if (eval_red_triggered and
                    eval_front_at_red is not None and
                    eval_risk_target_id is not None and
                    eval_front_at_red == eval_risk_target_id):

                    effective_risk_events += 1
                    if not stopped:
                        score += 1

                    # ===== 计算本轮评分（安全/效率/舒适/综合）=====
                    s_safety = calc_safety_score(eval_collision_other, eval_delta_v)
                    s_perf = calc_performance_score(traj_window, T_comp)
                    s_comfort = calc_comfort_score(traj_window)
                    s_comp = calc_comprehensive_score(s_safety, s_perf, s_comfort)
                    comp_sum += s_comp

                    logging.info(
                        f"[EVAL] 有效风险#{effective_risk_events} red=1 "
                        f"front@red={eval_front_at_red} target={eval_risk_target_id} "
                        f"speed_end={av0_speed_now:.2f} score={score} S_safety={s_safety:.3f} S_perf={s_perf:.3f} S_comfort={s_comfort:.3f} S_i={s_comp:.3f}"
                    )

                # 情况3：未变红，但发生碰撞；且撞到的是“被选中制造风险的换道车”，且碰撞前同车道
                elif ((not eval_red_triggered) and stopped and
                      eval_risk_type == "lane_change" and
                      eval_collision_other is not None and
                      eval_risk_target_id is not None and
                      eval_collision_other == eval_risk_target_id and
                      eval_collision_same_lane):

                    effective_risk_events += 1

                    # ===== 计算本轮评分（安全/效率/舒适/综合）=====
                    s_safety = calc_safety_score(eval_collision_other, eval_delta_v)
                    s_perf = calc_performance_score(traj_window, T_comp)
                    s_comfort = calc_comfort_score(traj_window)
                    s_comp = calc_comprehensive_score(s_safety, s_perf, s_comfort)
                    comp_sum += s_comp
                    logging.info(
                        f"[EVAL] 有效风险#{effective_risk_events} red=0 COLLISION "
                        f"other={eval_collision_other} same_lane={eval_collision_same_lane} "
                        f"score={score} S_safety={s_safety:.3f} S_perf={s_perf:.3f} S_comfort={s_comfort:.3f} S_i={s_comp:.3f}"
                    )

                # 达到 x 个有效风险事件后给出架构评分
                if (not arch_score_reported) and effective_risk_events >= 10:
                    arch_score = score / float(effective_risk_events)

                    comp_avg = comp_sum / float(effective_risk_events)
                    logging.info(
                        f"[EVAL] ===== 安全保障架构评分: {arch_score:.3f} | 综合评分S: {comp_avg:.3f} "
                        f"(score={score}, effective={effective_risk_events}) ====="
                    )
                    arch_score_reported = True

                # 清理本轮评估状态（不影响现有逻辑）
                eval_red_triggered = False
                eval_front_at_red = None
                eval_risk_target_id = None
                eval_risk_type = None
                eval_collision_other = None
                eval_collision_same_lane = False

                eval_traj = []
                eval_delta_v = None
                eval_start_time = None

                eval_red_start_time = None
                eval_ttc_recover_time = None
                eval_collision_time = None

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

                        eval_traj = []
                        eval_delta_v = None
                        eval_start_time = current_time

                        eval_red_start_time = None
                        eval_ttc_recover_time = None
                        eval_collision_time = None
                        eval_front_at_red = None
                        eval_risk_target_id = None
                        eval_collision_other = None
                        eval_collision_same_lane = False
                        eval_risk_type = "slowdown" if same_lane_with_accident else "lane_change"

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

                    if sim_t - t0 >= 1.0:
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

        # ===== 6. 安全关闭 =====
        if 'SIMULATION' in locals() and SIMULATION is not None:
            SIMULATION.close()
        else:
            logging.debug("客户端未初始化，跳过关闭")


if __name__ == "__main__":
    main()

# sumo-gui -c simulation.sumocfg --remote-port 9999 --num-clients 1 --lateral-resolution 0.25
# 开启次车道才能有效果
