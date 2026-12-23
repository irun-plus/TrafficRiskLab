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
def select_av0():
    """
    选择满足条件的 av_0：
    - 位于车道 ID 为 '-10_1' 的车道上
    返回 av_0 的 ID，若无则返回 None。
    """
    all_vehicles = traci.vehicle.getIDList()
    candidates = []
    min_distance = 0
    max_distance = 50

    for veh_id in all_vehicles:
        try:

            # 获取车辆所在车道ID
            lane_id = traci.vehicle.getLaneID(veh_id)

            # 检查车道ID是否以"-10_1"开头
            if lane_id != "-10_1":  # 严格等于目标车道
                continue

            # 获取车辆行驶总距离
            road_distance = traci.vehicle.getLanePosition(veh_id)

            # 检查行驶距离
            if not (min_distance <= road_distance <= max_distance):
                continue

            candidates.append(veh_id)

        except traci.TraCIException:
            continue  # 忽略已离开路网的车辆
        except Exception as e:
            print(f"处理车辆 {veh_id} 时出错: {str(e)}")

    # 随机选择并配置自车
    if candidates:
        selected_veh = random.choice(candidates)

        # 视觉标记（蓝色）
        traci.vehicle.setColor(selected_veh, (0, 0, 255))

        # 关键控制设置：禁用SUMO默认行为
        traci.vehicle.setSpeedMode(selected_veh, 0)  # 禁用速度控制
        traci.vehicle.setLaneChangeMode(selected_veh, 0)  # 禁用换道控制
        traci.vehicle.changeSublane(selected_veh, 3.5)
        print(f"选定自车 av_0: {selected_veh} | 车道: {traci.vehicle.getLaneID(selected_veh)}")
        return selected_veh

    print(f"警告：在 -10_1 未找到符合条件的车辆 (共{len(all_vehicles)}辆车)")
    return None

# ==================================================================================================
# -- 风险研判 -------------------------------------------------------------------------------
# ==================================================================================================
def detect_ttc_risk_vehicles_simple(ttc_threshold):
    """
    简化版TTC风险检测：仅当TTC < 阈值时判定为风险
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
    CYCLE_PERIOD = 1300  # 每隔CYCLE_PERIOD步尝试选择一次
    ACTIVE_DURATION = 1200  # 被选中的车辆保持“自车”身份的持续时间
    last_selection_step = 0

    # 请替换为您的配置文件路径
    cfg_file = "collect_accident_data_rou/simulation.sumocfg"

    # 创建仿真实例，启用GUI
    simulation = SumoSimulation(cfg_file, step_length=0.01, sumo_gui=True)

    try:
        # 运行18000步
        for i in range(18000):
            simulation.tick()
            current_time = traci.simulation.getTime()  # 获取当前仿真时间(秒)

            if i % 100 == 0:  # 每100步 = 1秒
                # 使用内联版检测函数
                risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=2.5)

                # =====【每一步进行TTC风险研判】=====
                TARGET_LANE = "-10_2"
                MIN_POSITION = 0
                MAX_POSITION = 150
                filtered_pairs = []

                for ego_id, front_id, ttc in risky_pairs:
                    try:
                        # 检查后车(ego)是否在目标车道和位置范围内
                        ego_lane = traci.vehicle.getLaneID(ego_id)
                        ego_pos = traci.vehicle.getLanePosition(ego_id)

                        if (ego_lane == TARGET_LANE and
                            MIN_POSITION <= ego_pos <= MAX_POSITION):
                            filtered_pairs.append((ego_id, front_id, ttc))

                    except traci.TraCIException:
                        continue  # 忽略已离开路网的车辆
                    except Exception as e:
                        print(f"过滤风险车辆时出错 ({ego_id}): {str(e)}")

                risky_pairs = filtered_pairs  # 应用新过滤条件

                # 打印风险车辆（每秒一次）
                for ego_id, front_id, ttc in risky_pairs:
                    if front_id == av0_vehicle:
                        print(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

            # =====【碰撞检测与移除】=====
            collisions = traci.simulation.getCollisions() # 移除所有发生碰撞的肇事车辆
            for c in collisions:
                collider_id = c.collider
                if collider_id in traci.vehicle.getIDList():
                    try:
                        traci.vehicle.remove(collider_id)
                    except traci.TraCIException:
                        pass

            # 3. 检查自车是否过期
            if av0_vehicle is not None and (i - last_selection_step) >= ACTIVE_DURATION:
                try:
                    traci.vehicle.setColor(av0_vehicle, (255, 255, 0))
                    traci.gui.trackVehicle("View #0", "")
                except:
                    pass
                av0_vehicle = None

            # 4. 周期性选择新自车并随机分配一个危险场景
            if  (i % CYCLE_PERIOD == 0):
                new_av0 = select_av0()
                if new_av0:
                    av0_vehicle = new_av0
                    last_selection_step = i
                    try:
                        traci.vehicle.setColor(av0_vehicle, (0, 0, 255))
                        traci.gui.trackVehicle("View #0", av0_vehicle)
                        traci.gui.setZoom("View #0", 400.0)

                    except traci.TraCIException:
                        av0_vehicle = None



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
