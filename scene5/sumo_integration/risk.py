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
            veh1, veh2 = find_close_vehicles(min_distance=15)

            if veh1 is not None and veh2 is not None:
                traci.vehicle.setSpeed(veh1, 0)
                traci.vehicle.setSpeed(veh2, 0)
                traci.vehicle.setSpeedMode(veh1, 00000)
                traci.vehicle.setSpeedMode(veh2, 00000)
                traci.vehicle.setLaneChangeMode(veh1, 0b000000000000)
                traci.vehicle.setLaneChangeMode(veh2, 0b000000000000)
                traci.vehicle.setColor(veh1, (255, 0, 0))
                traci.vehicle.setColor(veh2, (255, 0, 0))
                traci.vehicle.moveTo(veh1, "-2_1", 1200)
                traci.vehicle.moveTo(veh2, "-2_1", 1210)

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
                traci.vehicle.setAcceleration(right_vehicle_id, -2, 3)
                traci.vehicle.setColor(right_vehicle_id, (255, 0, 0))

                print(f"强制 {right_vehicle_id} 向左变道")
                self.lane_change_done = True
                return True
            if surrounding_vehicles['left'] is not None:
                left_vehicle_id = surrounding_vehicles['left']
                traci.vehicle.setSpeedMode(left_vehicle_id, 00000)
                traci.vehicle.setLaneChangeMode(left_vehicle_id, 0b000000000000)
                traci.vehicle.changeSublane(left_vehicle_id, -3.5)
                traci.vehicle.setAcceleration(left_vehicle_id, -2, 3)
                traci.vehicle.setColor(left_vehicle_id, (255, 0, 0))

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
                traci.vehicle.setColor(self.front_vehicle_id, (255, 0, 0))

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
class SumoSimulation(object):
    """
    SumoSimulation is responsible for the management of the sumo simulation.
    """
    def __init__(self, cfg_file, step_length, host=None, port=None, sumo_gui=False, client_order=1):
        if sumo_gui is True:
            sumo_binary = sumolib.checkBinary('sumo-gui')
        else:
            sumo_binary = sumolib.checkBinary('sumo')

        if host is None or port is None:
            logging.info('Starting new sumo server...')
            if sumo_gui is True:
                logging.info('Remember to press the play button to start the simulation')

            traci.start([sumo_binary,
                '--configuration-file', cfg_file,
                '--step-length', str(step_length),
                '--lateral-resolution', '0.25',
                '--collision.check-junctions'
            ])

        else:
            logging.info('Connection to sumo server. Host: %s Port: %s', host, port)
            traci.init(host=host, port=port)

        traci.setOrder(client_order)

        # To keep track of the vehicle classes for which a route has been generated in sumo.
        self._routes = set()

        # Variable to asign an id to new added actors.
        self._sequential_id = 0

        # Structures to keep track of the spawned and destroyed vehicles at each time step.
        self.spawned_actors = set()
        self.destroyed_actors = set()

    def tick(self):
        """
        Tick to sumo simulation.
        """
        try:
            traci.simulationStep()
            return True
        except traci.exceptions.FatalTraCIError as e:
            print("[Fatal] SUMO connection closed:", e)
            return False

    @staticmethod
    def close():
        """
        Closes traci client.
        """
        traci.close()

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
            if veh_edge == acc_edge and accident_lane_pos - 400 < veh_lane_pos < accident_lane_pos - 300 and veh_lane != "-2_1": # 划定一个合理的范围，能体现前方事故场景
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
        traci.vehicle.setSpeed(selected_veh, selected_veh_speed)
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

# 在sumo_simulation_front.py文件末尾添加以下代码
def main():
    """示例主函数，用于测试带GUI的仿真"""
    # 变量初始化
    av0_vehicle = None
    current_risk_scenario = None  # 当前随机选中的危险场景
    CYCLE_PERIOD = 1100  # 每隔CYCLE_PERIOD步尝试选择一次
    ACTIVE_DURATION = 1000  # 被选中的车辆保持“自车”身份的持续时间
    last_selection_step = 0

    # ===== 新增：存储事故位置信息 =====
    accident_edge = None  # 事故所在道路
    accident_lane_pos = 0.0  # 事故点位置

    # 请替换为您的配置文件路径
    cfg_file = "collect_accident_data_rou/simulation.sumocfg"

    # 创建仿真实例，启用GUI
    simulation = SumoSimulation(cfg_file, step_length=0.01, sumo_gui=True)

    # 制造前方交通事故步骤1
    accident_scenario = AccidentScenario()

    try:
        # 运行20000步
        for i in range(18000):
            simulation.tick()
            current_time = traci.simulation.getTime()  # 获取当前仿真时间(秒)

            # ===== 新增：获取事故位置（只需执行一次）=====
            if accident_scenario.accident_created and accident_edge is None:
                try:
                    veh1, veh2 = accident_scenario.accident_vehicles
                    pos1 = traci.vehicle.getLanePosition(veh1)
                    pos2 = traci.vehicle.getLanePosition(veh2)
                    accident_lane_pos = min(pos1, pos2)
                    accident_edge = traci.vehicle.getRoadID(veh1)
                except:
                    pass  # 异常处理保持简洁

            # =====【每一步进行TTC风险研判】=====
            if i > 2000 and i % 100 == 0:  # 每100步 = 1秒 , 事故发生后开始
                # 使用内联版检测函数 (已包含TTC计算逻辑)
                risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=2.5) # 传入ttc阈值

                # ===== 新增：仅检测事故区域后方400米内 =====
                if accident_edge:  # 确保事故位置已获取
                    filtered_pairs = []
                    for ego_id, front_id, ttc in risky_pairs:
                        try:
                            # 检查后车是否在事故区域
                            if (traci.vehicle.getRoadID(ego_id) == accident_edge and
                                    accident_lane_pos - 400 <= traci.vehicle.getLanePosition(
                                        ego_id) <= accident_lane_pos + 200):
                                filtered_pairs.append((ego_id, front_id, ttc))
                        except:
                            continue
                    risky_pairs = filtered_pairs  # 替换为过滤后的结果

                # 打印风险车辆（每秒一次）
                for ego_id, front_id, ttc in risky_pairs:
                    if ego_id == av0_vehicle: # 只看自车
                        print(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

            # =====【碰撞检测与移除】=====
            collisions = traci.simulation.getCollisions() # 移除所有发生碰撞的肇事车辆（保留受害者）
            for c in collisions:
                collider_id = c.collider
                if collider_id in traci.vehicle.getIDList():
                    try:
                        traci.vehicle.remove(collider_id)
                    except traci.TraCIException:
                        pass

            # 制造前方交通事故步骤2
            current_time = traci.simulation.getTime()
            accident_scenario.execute(current_time)

            # 2. 如果存在自车且有选定的危险场景，则执行
            if av0_vehicle and current_risk_scenario:
                # 简单判断类型来决定是否传ID (因为原有类定义不统一)
                if isinstance(current_risk_scenario, LaneChangeScenario):
                    current_risk_scenario.execute(current_time, ego_vehicle_id=av0_vehicle)
                else:
                    current_risk_scenario.execute(current_time)

            # 3. 检查自车是否过期
            if av0_vehicle is not None and (i - last_selection_step) >= ACTIVE_DURATION:
                try:
                    traci.vehicle.setColor(av0_vehicle, (255, 255, 0))
                    traci.gui.trackVehicle("View #0", "")
                except:
                    pass
                av0_vehicle = None
                current_risk_scenario = None  # 【重置】自车过期，场景清空

            # 4. 周期性选择新自车并随机分配一个危险场景
            if accident_scenario.accident_created and (i % CYCLE_PERIOD == 0):
                new_av0 = select_av0(accident_scenario.accident_vehicles, current_time)
                if new_av0:
                    av0_vehicle = new_av0
                    last_selection_step = i
                    try:
                        traci.vehicle.setColor(av0_vehicle, (0, 0, 255))
                        traci.gui.trackVehicle("View #0", av0_vehicle)
                        traci.gui.setZoom("View #0", 1500.0)

                        # 检查事故车是否还存在（可能已被移除）
                        existing_accident_vehicles = []
                        for acc_veh in accident_scenario.accident_vehicles:
                            try:
                                # 尝试获取车道ID，如果成功说明车辆还存在
                                traci.vehicle.getLaneID(acc_veh)
                                existing_accident_vehicles.append(acc_veh)
                            except traci.TraCIException:
                                # 车辆可能已被移除
                                continue

                        # 获取自车车道和事故车车道信息
                        av0_lane = traci.vehicle.getLaneID(av0_vehicle)
                        accident_vehicles = accident_scenario.accident_vehicles

                        # 判断自车与事故车的车道关系
                        same_lane_with_accident = False

                        # 如果还有存在的事故车
                        if existing_accident_vehicles:
                            for acc_veh in existing_accident_vehicles:
                                try:
                                    acc_lane = traci.vehicle.getLaneID(acc_veh)
                                    if av0_lane == acc_lane:
                                        same_lane_with_accident = True
                                        break
                                except traci.TraCIException:
                                    continue

                        # 根据车道关系选择场景
                        if same_lane_with_accident:
                            # 自车与至少一个事故车在同一车道，使用前车减速场景
                            current_risk_scenario = FrontVehicleSlowdownScenario(ego_vehicle_id=av0_vehicle)
                            print(f"自车 {av0_vehicle} 与事故车在同一车道 {av0_lane}，分配前车减速场景")
                        else:
                            # 自车与所有事故车都不在同一车道，使用换道场景
                            current_risk_scenario = LaneChangeScenario()
                            # 如果需要，可以将自车ID传递给换道场景
                            # current_risk_scenario = LaneChangeScenario(ego_vehicle_id=av0_vehicle)
                            print(f"自车 {av0_vehicle} 在车道 {av0_lane}，与事故车不在同一车道，分配换道场景")

                        if 10 < current_time < 180: # 有效风险场景触发时间内
                            print(f"已随机分配场景: {type(current_risk_scenario).__name__}")

                    except traci.TraCIException:
                        av0_vehicle = None
                        current_risk_scenario = None

            # 为了放慢仿真速度，以便观察，可以取消下面的注释
            # time.sleep(0.1)
    except KeyboardInterrupt:
        print("仿真被用户中断")
    except Exception as e:
        print(f"仿真出错: {e}")
    finally:
        simulation.close()

if __name__ == "__main__":
    main()
