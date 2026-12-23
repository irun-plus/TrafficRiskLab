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

### 记录风险轨迹 ###
# ==================================================================================================
# -- risk trace recorder ---------------------------------------------------------------------------
# ==================================================================================================

class SumoDataRecorder:
    """
    记录每辆车轨迹 + 碰撞事件，用于后续风险场景回放
    - vehicle_trace_*.csv: 每个时间点每辆车一行
    - collisions_*.csv: 碰撞事件记录
    """

    def __init__(self, output_dir="sumo_data", record_interval=0.01, flush_interval=1.0):
        self.output_dir = output_dir
        os.makedirs(self.output_dir, exist_ok=True)

        self.record_interval = float(record_interval)   # 例如 0.01s
        self.flush_interval = float(flush_interval)     # 例如每 1s flush 一次

        timestamp = time.strftime("%Y%m%d-%H%M%S")
        self.vehicle_path = f"{self.output_dir}/vehicle_trace_{timestamp}.csv"
        self.collision_path = f"{self.output_dir}/collisions_{timestamp}.csv"

        self.vehicle_file = open(self.vehicle_path, "w", newline="")
        self.collision_file = open(self.collision_path, "w", newline="")

        self.vehicle_writer = csv.writer(self.vehicle_file)
        self.collision_writer = csv.writer(self.collision_file)

        # 表头（保持与你参考代码一致）
        self.vehicle_writer.writerow([
            "timestamp", "vehicle_id", "x", "y", "vType", "speed", "angle",
            "acceleration", "lane_id", "edge_id"
        ])
        self.collision_writer.writerow([
            "timestamp", "collision_id", "vehicle1", "vehicle2", "collision_type"
        ])

        # 碰撞去重
        self.collision_counter = 0
        self.recorded_collisions = set()

        # 节流控制
        self._last_record_time = -1e9
        self._last_flush_time = -1e9

    def record_vehicle_state(self, sim_time):
        """记录所有车辆的状态（一次调用：写入当前时刻所有车辆）"""
        veh_ids = traci.vehicle.getIDList()
        for vehicle_id in veh_ids:
            try:
                pos = traci.vehicle.getPosition(vehicle_id)
                speed = traci.vehicle.getSpeed(vehicle_id)
                angle = traci.vehicle.getAngle(vehicle_id)
                accel = traci.vehicle.getAcceleration(vehicle_id)
                lane_id = traci.vehicle.getLaneID(vehicle_id)
                edge_id = traci.vehicle.getRoadID(vehicle_id)
                vType = traci.vehicle.getTypeID(vehicle_id)

                # sim_time 用 float 写入即可（后续回放时也更好解析）
                self.vehicle_writer.writerow([
                    sim_time, vehicle_id, pos[0], pos[1],
                    vType, speed, angle, accel, lane_id, edge_id
                ])
            except traci.TraCIException:
                continue

    def record_collisions(self, sim_time):
        """检测并记录碰撞事件"""
        try:
            collisions = traci.simulation.getCollisions()
        except traci.TraCIException:
            return

        for collision in collisions:
            collider = getattr(collision, "collider", "")
            victim = getattr(collision, "victim", "")
            collision_type = getattr(collision, "type", "")

            collision_key = (collider, victim, collision_type)
            if collision_key in self.recorded_collisions:
                continue
            self.recorded_collisions.add(collision_key)

            collision_id = f"collision_{self.collision_counter}"
            self.collision_counter += 1

            self.collision_writer.writerow([
                sim_time, collision_id, collider, victim, collision_type
            ])

    def maybe_record(self, sim_time):
        """
        按 record_interval 节流：到了间隔才真正写入
        """
        # 允许浮点误差
        if (sim_time - self._last_record_time) + 1e-12 < self.record_interval:
            return

        self.record_vehicle_state(sim_time)
        self.record_collisions(sim_time)

        self._last_record_time = sim_time

        # 定期 flush，降低异常中断丢数据风险
        if (sim_time - self._last_flush_time) >= self.flush_interval:
            try:
                self.vehicle_file.flush()
                self.collision_file.flush()
            except Exception:
                pass
            self._last_flush_time = sim_time

    def close(self):
        """关闭所有文件"""
        try:
            self.vehicle_file.flush()
            self.collision_file.flush()
        except Exception:
            pass
        try:
            self.vehicle_file.close()
        except Exception:
            pass
        try:
            self.collision_file.close()
        except Exception:
            pass

### 只记录自车 ###
    def record_vehicle_state_by_ids(self, sim_time, vehicle_ids):
        """只记录指定车辆集合的状态"""
        for vehicle_id in vehicle_ids:
            try:
                pos = traci.vehicle.getPosition(vehicle_id)
                speed = traci.vehicle.getSpeed(vehicle_id)
                angle = traci.vehicle.getAngle(vehicle_id)
                accel = traci.vehicle.getAcceleration(vehicle_id)
                lane_id = traci.vehicle.getLaneID(vehicle_id)
                edge_id = traci.vehicle.getRoadID(vehicle_id)
                vType = traci.vehicle.getTypeID(vehicle_id)

                self.vehicle_writer.writerow([
                    sim_time, vehicle_id, pos[0], pos[1],
                    vType, speed, angle, accel, lane_id, edge_id
                ])
            except traci.TraCIException:
                continue

    def maybe_record_focus(self, sim_time, ego_id=None, radius=100.0):
        """
        只记录 ego_id 以及其周围 radius 米内的车辆（包含前/后/左右近邻 + 同车道100m内车辆可选）
        """
        if ego_id is None or ego_id not in traci.vehicle.getIDList():
            return

        if (sim_time - self._last_record_time) + 1e-12 < self.record_interval:
            return

        ids_to_record = set()
        ids_to_record.add(ego_id)

        # 1) 用你已有的“前后车”能力：leader/follower（纵向100m）
        try:
            leader = traci.vehicle.getLeader(ego_id, radius)
            if leader and leader[0]:
                ids_to_record.add(leader[0])
        except traci.TraCIException:
            pass

        try:
            follower = traci.vehicle.getFollower(ego_id, radius)
            if follower and follower[0]:
                ids_to_record.add(follower[0])
        except traci.TraCIException:
            pass

        # 2) 左右相邻车（最近的）
        try:
            left_neighbors = traci.vehicle.getNeighbors(ego_id, 0b00000010)
            if left_neighbors:
                # left_neighbors: list of tuples (vehID, dist) or similar
                left_list = list(left_neighbors)
                left_list.sort(key=lambda x: abs(x[1]))
                if left_list and left_list[0][0]:
                    ids_to_record.add(left_list[0][0])
        except traci.TraCIException:
            pass

        try:
            right_neighbors = traci.vehicle.getNeighbors(ego_id, 0b00000011)
            if right_neighbors:
                right_list = list(right_neighbors)
                right_list.sort(key=lambda x: abs(x[1]))
                if right_list and right_list[0][0]:
                    ids_to_record.add(right_list[0][0])
        except traci.TraCIException:
            pass

        # 3) （可选增强）同一条 edge 上，欧氏距离 <= radius 的车都记录
        #    这样比“只取左右最近”更接近你说的“100米内”
        try:
            ego_pos = traci.vehicle.getPosition(ego_id)
            ego_edge = traci.vehicle.getRoadID(ego_id)
            for vid in traci.vehicle.getIDList():
                if vid == ego_id:
                    continue
                try:
                    if traci.vehicle.getRoadID(vid) != ego_edge:
                        continue
                    p = traci.vehicle.getPosition(vid)
                    d = ((p[0] - ego_pos[0]) ** 2 + (p[1] - ego_pos[1]) ** 2) ** 0.5
                    if d <= radius:
                        ids_to_record.add(vid)
                except traci.TraCIException:
                    continue
        except traci.TraCIException:
            pass

        # 写入：只写 ids_to_record
        self.record_vehicle_state_by_ids(sim_time, ids_to_record)
        self.record_collisions(sim_time)

        self._last_record_time = sim_time

        if (sim_time - self._last_flush_time) >= self.flush_interval:
            try:
                self.vehicle_file.flush()
                self.collision_file.flush()
            except Exception:
                pass
            self._last_flush_time = sim_time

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

    def execute(self, current_time, ego_vehicle_id="av_0"):
        if self.start_time <= current_time <= self.end_time and not self.lane_change_done:
            surrounding_vehicles = get_surrounding_vehicles_traci(ego_vehicle_id)

            if surrounding_vehicles['right'] is not None:
                right_vehicle_id = surrounding_vehicles['right']
                traci.vehicle.setSpeedMode(right_vehicle_id, 00000)
                traci.vehicle.setLaneChangeMode(right_vehicle_id, 0b000000000000)
                traci.vehicle.changeSublane(right_vehicle_id, 3.5)
                traci.vehicle.setMaxSpeedLat(right_vehicle_id, 3.5)
                traci.vehicle.setAcceleration(right_vehicle_id, -2, 3)
                traci.vehicle.setColor(right_vehicle_id, (0, 255, 0))

                print(f"强制 {right_vehicle_id} 向左变道")
                self.lane_change_done = True
                return True
            if surrounding_vehicles['left'] is not None:
                left_vehicle_id = surrounding_vehicles['left']
                traci.vehicle.setSpeedMode(left_vehicle_id, 00000)
                traci.vehicle.setLaneChangeMode(left_vehicle_id, 0b000000000000)
                traci.vehicle.changeSublane(left_vehicle_id, -3.5)
                traci.vehicle.setMaxSpeedLat(left_vehicle_id, 3.5)
                traci.vehicle.setAcceleration(left_vehicle_id, -2, 3)
                traci.vehicle.setColor(left_vehicle_id, (0, 255, 0))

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
        port=51404,          # 必须与 SUMO 启动命令的 --remote-port 一致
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
    CYCLE_PERIOD_T = 10.0        # 自车选择周期
    ACTIVE_DURATION_T = 7.0     # 自车有效时间
    TTC_CHECK_PERIOD = 1.0       # TTC检测周期

    last_selection_time = -1e9  # 上次选择自车时间
    last_ttc_check_time = -1e9  # 上次TTC检测时间

    accident_edge = None        # 事故道路
    accident_lane_pos = 0.0     # 事故位置

    collided = {}  # vid -> (t0, lane_pos, moved_bool)
    controller = RedInterveneController()

    # ===== ADD: 初始化轨迹记录器 =====
    recorder = SumoDataRecorder(
        output_dir="sumo_data",
        record_interval=0.01,  # 10ms 记录一次（前提：SUMO step-length = 0.01）
        flush_interval=1.0  # 每 1 秒 flush 一次
    )

    try:
        logging.info("开始仿真循环...")

        # ===== 3. 事件驱动主循环（修复核心）=====
        while SIMULATION.connected and traci.simulation.getTime() < 180.0:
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

            # 4.2 TTC 风险研判（每 1 秒一次）
            if current_time > 20 and (current_time - last_ttc_check_time) >= TTC_CHECK_PERIOD:
                last_ttc_check_time = current_time
                risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=2.5)

                # 4.2.1 仅关注事故区域
                if accident_edge:
                    filtered_pairs = []
                    for ego_id, front_id, ttc in risky_pairs:
                        try:
                            if (traci.vehicle.getRoadID(ego_id) == accident_edge and
                                accident_lane_pos - 400 <= traci.vehicle.getLanePosition(ego_id) <= accident_lane_pos + 200):
                                filtered_pairs.append((ego_id, front_id, ttc))
                        except:
                            continue
                    risky_pairs = filtered_pairs

                # 4.2.2 仅打印自车风险
                for ego_id, front_id, ttc in risky_pairs:
                    if ego_id == av0_vehicle :
                        logging.warning(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

            # 4.4 事故场景推进
            accident_scenario.execute(current_time)

            # 4.5 执行危险场景
            if av0_vehicle and current_risk_scenario:
                if isinstance(current_risk_scenario, LaneChangeScenario):
                    current_risk_scenario.execute(current_time, ego_vehicle_id=av0_vehicle)
                else:
                    current_risk_scenario.execute(current_time)

            # 4.6 自车过期判定
            if av0_vehicle and (current_time - last_selection_time) >= ACTIVE_DURATION_T:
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

            # ===== 碰撞检测与“原地1秒 + 移到应急车道 + 变白” =====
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
                            if (not moved) and (sim_t - t0 >= 1.0):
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

                    # # ===== ADD: 记录轨迹与碰撞（按 0.01s 节流）=====
                    # try:
                    #     recorder.maybe_record(current_time)
                    # except Exception as e:
                    #     logging.warning(f"轨迹记录失败 @ t={current_time:.2f}s: {str(e)}")

                # 只记录自车 + 周围100m
                try:
                    recorder.maybe_record_focus(current_time, ego_id=av0_vehicle, radius=100.0)
                except Exception as e:
                    logging.warning(f"轨迹记录失败 @ t={current_time:.2f}s: {str(e)}")

        logging.info("仿真正常完成")

    except KeyboardInterrupt:
        logging.info("用户中断仿真")
    except Exception as e:
        logging.exception(f"严重错误: {str(e)}")
    finally:
        # ===== ADD: 关闭轨迹记录器 =====
        try:
            if 'recorder' in locals() and recorder is not None:
                recorder.close()
                logging.info("轨迹文件已写入并关闭")
        except Exception:
            pass

        # ===== 6. 安全关闭 =====
        if 'SIMULATION' in locals() and SIMULATION is not None:
            SIMULATION.close()
        else:
            logging.debug("客户端未初始化，跳过关闭")


if __name__ == "__main__":
    main()

# sumo-gui -c simulation.sumocfg --remote-port 9999 --num-clients 1 --lateral-resolution 0.25
# 开启次车道才能有效果
