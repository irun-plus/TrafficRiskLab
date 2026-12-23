import argparse
import traci
import os
import csv
import time
import math
from collections import defaultdict

# 全局常量（会在 main 里用 args.step_length 覆盖）
SIMULATION_STEP = 0.01  # 时间步长0.05秒必须与sumo中默认的时间步保持一致性
BUFFER_TIME = 2.0  # 事故后的缓冲时间


def calculate_distance(x1, y1, x2, y2):
    """计算两点之间的欧几里得距离"""
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


def load_accident_data(collision_file):
    """加载事故数据，返回包含事故详情的列表"""
    accidents = []
    with open(collision_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            accidents.append({
                'timestamp': float(row['timestamp']),
                'vehicle1': row['vehicle1'],
                'vehicle2': row['vehicle2']
            })
    return sorted(accidents, key=lambda x: x['timestamp'])


def get_accident_center(vehicle_file, accident):
    """获取事故发生时的中心位置"""
    vid1, vid2 = accident['vehicle1'], accident['vehicle2']
    accident_time = accident['timestamp']
    positions = {vid1: None, vid2: None}

    # 第一次读取：获取两辆车在事故时间点的位置
    with open(vehicle_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row['vehicle_id']
            if vid in [vid1, vid2]:
                timestamp = float(row['timestamp'])
                # 寻找最接近事故时间点的位置
                if abs(timestamp - accident_time) < SIMULATION_STEP:
                    positions[vid] = (float(row['x']), float(row['y']))

            # 如果两辆车的位置都已找到，提前退出
            if positions[vid1] and positions[vid2]:
                break

    # 计算两车位置的中心点
    if positions[vid1] and positions[vid2]:
        center_x = (positions[vid1][0] + positions[vid2][0]) / 2
        center_y = (positions[vid1][1] + positions[vid2][1]) / 2
        return (center_x, center_y)
    return None


def determine_time_window(vehicle_file, accident, accident_center):
    """动态确定时间窗口：从车辆进入100米范围到事故后2秒"""
    vid1, vid2 = accident['vehicle1'], accident['vehicle2']
    accident_time = accident['timestamp']
    vehicle_trajectories = defaultdict(list)
    min_start_time = float('inf')

    # 收集事故车辆的完整轨迹
    with open(vehicle_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row['vehicle_id']
            if vid in [vid1, vid2]:
                timestamp = float(row['timestamp'])
                x, y = float(row['x']), float(row['y'])
                vehicle_trajectories[vid].append((timestamp, x, y))

    # 分析每辆车进入100米范围的时间
    for vid, trajectory in vehicle_trajectories.items():
        trajectory.sort(key=lambda x: x[0])

        for ts, x, y in trajectory:
            if ts > accident_time:
                break
            dist = calculate_distance(x, y, accident_center[0], accident_center[1])
            if dist <= 100:
                min_start_time = min(min_start_time, ts)
                break

    # 如果未找到合适时间点，使用默认值
    if min_start_time == float('inf'):
        min_start_time = accident_time - 10.0  # 默认回溯10秒

    return min_start_time, accident_time + BUFFER_TIME


def filter_vehicles(vehicle_file, accident, accident_center, start_time, end_time):
    """筛选事故车辆及附近车辆"""
    target_vehicles = set([accident['vehicle1'], accident['vehicle2']])
    all_vehicle_data = defaultdict(list)
    relevant_vehicles = set()

    # 第一次遍历：识别相关车辆（事故车 + 100m 内车辆）
    with open(vehicle_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row['vehicle_id']
            timestamp = float(row['timestamp'])

            if start_time <= timestamp <= end_time:
                x, y = float(row['x']), float(row['y'])
                if (vid in target_vehicles) or (
                        calculate_distance(x, y, accident_center[0], accident_center[1]) <= 100):
                    relevant_vehicles.add(vid)

    # 第二次遍历：收集相关车辆轨迹
    with open(vehicle_file, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row['vehicle_id']
            if vid in relevant_vehicles:
                timestamp = float(row['timestamp'])
                if start_time <= timestamp <= end_time:
                    all_vehicle_data[vid].append({
                        'timestamp': timestamp,
                        'x': float(row['x']),
                        'y': float(row['y']),
                        'speed': float(row['speed']),
                        'angle': float(row['angle']),
                        'lane_id': row['lane_id'],
                        'edge_id': row['edge_id'],
                        'vType': row['vType']
                    })

    for vid in all_vehicle_data:
        all_vehicle_data[vid].sort(key=lambda p: p['timestamp'])

    return all_vehicle_data


def start_sumo_traci(sumo_cfg_file, step_length=0.01, sumo_gui=True, extra_sumo_args=None):
    """
    直接启动 SUMO，并建立 TraCI 连接
    需要你本机已安装 sumo/sumo-gui 且可在 PATH 中找到。
    """
    sumo_binary = "sumo-gui" if sumo_gui else "sumo"
    cmd = [sumo_binary, "-c", sumo_cfg_file, "--step-length", str(step_length)]
    if extra_sumo_args:
        cmd.extend(extra_sumo_args)
    traci.start(cmd)


def replay_accident(vehicle_data, start_time, end_time, accident):
    """
    使用 traci 的 moveToXY 函数复现事故（纯 SUMO）
    """
    print(f"启动SUMO回放，时间范围: {start_time:.2f}s 到 {end_time:.2f}s")

    accident_vehicles = {accident['vehicle1'], accident['vehicle2']}

    # 创建虚拟路线（用于 traci.vehicle.add）
    try:
        edge_list = traci.edge.getIDList()
        if edge_list:
            dummy_edge = edge_list[0]
            if "dummy_route" not in traci.route.getIDList():
                traci.route.add("dummy_route", [dummy_edge])
            print(f"创建/复用虚拟路线: dummy_route 使用边 {dummy_edge}")
        else:
            print("警告: 没有找到可用的边来创建虚拟路线")
    except traci.TraCIException as e:
        print(f"创建虚拟路线时出错: {e}")

    created_vehicles = set()

    current_time = start_time
    total_steps = int((end_time - start_time) / SIMULATION_STEP) + 1
    print(f"开始复现，总步数: {total_steps}")

    step_count = 0

    while current_time <= end_time:
        step_count += 1

        # 推进 SUMO 一个 step（SUMO 时间会按 step-length 自增）
        traci.simulationStep()

        # 处理所有车辆
        for vehicle_id, trajectory in vehicle_data.items():
            # 如果车辆尚未创建：在它第一次出现的时间点附近创建
            if vehicle_id not in created_vehicles:
                first_point = None
                for point in trajectory:
                    if point['timestamp'] >= current_time - SIMULATION_STEP:
                        first_point = point
                        break

                if first_point and first_point['timestamp'] <= current_time + SIMULATION_STEP:
                    try:
                        lane_parts = first_point['lane_id'].split('_')
                        edge_id = lane_parts[0]
                        lane_index = int(lane_parts[-1]) if len(lane_parts) > 1 else 0

                        traci.vehicle.add(
                            vehID=vehicle_id,
                            routeID="dummy_route",
                            depart="now",
                            departPos=0,
                            departSpeed=0,
                            departLane=lane_index,
                            typeID=first_point['vType']
                        )
                        if vehicle_id in accident_vehicles:
                            traci.vehicle.setColor(vehicle_id, (255, 0, 0))
                            print(f"设置事故车辆 {vehicle_id} 为红色")

                        created_vehicles.add(vehicle_id)
                        print(f"在时间 {current_time:.2f}s 创建车辆 {vehicle_id}")
                    except traci.TraCIException as e:
                        print(f"创建车辆 {vehicle_id} 时出错: {e}")

            # 移动车辆到当前时间对应的位置
            if vehicle_id in created_vehicles:
                closest_point = None
                min_diff = float('inf')

                for point in trajectory:
                    time_diff = abs(point['timestamp'] - current_time)
                    if time_diff < min_diff:
                        min_diff = time_diff
                        closest_point = point

                if closest_point and min_diff < SIMULATION_STEP:
                    try:
                        lane_parts = closest_point['lane_id'].split('_')
                        edge_id = lane_parts[0]
                        lane_index = int(lane_parts[-1]) if len(lane_parts) > 1 else 0

                        traci.vehicle.moveToXY(
                            vehicle_id,
                            edge_id,
                            lane_index,
                            closest_point['x'],
                            closest_point['y'],
                            closest_point['angle'],
                            keepRoute=2,
                            matchThreshold=100
                        )
                        traci.vehicle.setSpeed(vehicle_id, closest_point['speed'])
                    except traci.TraCIException as e:
                        print(f"移动车辆 {vehicle_id} 时出错: {e}")

        current_time += SIMULATION_STEP


def main():
    global SIMULATION_STEP

    argparser = argparse.ArgumentParser(description=__doc__)
    argparser.add_argument('--sumo_cfg_file', type=str,
                           help='sumo configuration file',
                           default="replay_accident_rou/simulation.sumocfg")
    argparser.add_argument('--sumo-gui', action='store_true',
                           help='run the gui version of sumo (default: False)')
    argparser.add_argument('--step-length', default=0.05, type=float,
                           help='set fixed delta seconds (default: 0.05s)')
    argparser.add_argument('--vehicle-trace', type=str,
                           help='车辆轨迹CSV文件',
                           default="sumo_data/vehicle_trace.csv")
    argparser.add_argument('--collision-trace', type=str,
                           help='事故记录CSV文件',
                           default="sumo_data/collisions.csv")
    argparser.add_argument('--collisions_number', type=int,
                           help='选择第几个碰撞事故(从0开始)',
                           default=0)
    args = argparser.parse_args()

    # 让全局步长与 SUMO 保持一致
    SIMULATION_STEP = float(args.step_length)

    try:
        # 启动 SUMO & TraCI
        start_sumo_traci(
            sumo_cfg_file=args.sumo_cfg_file,
            step_length=args.step_length,
            sumo_gui=args.sumo_gui
        )

        # 步骤1: 加载事故数据
        accidents = load_accident_data(args.collision_trace)
        if not accidents:
            print("未找到事故数据")
            return

        if args.collisions_number < 0 or args.collisions_number >= len(accidents):
            print(f"collisions_number 越界：共有 {len(accidents)} 条事故记录，你给的是 {args.collisions_number}")
            return

        accident = accidents[args.collisions_number]
        print(f"复现事故发生在 {accident['timestamp']:.2f} 秒")
        print(f"涉及车辆: {accident['vehicle1']} 和 {accident['vehicle2']}")

        # 步骤2: 动态确定事故中心点和时间窗口
        accident_center = get_accident_center(args.vehicle_trace, accident)
        if not accident_center:
            print("无法确定事故中心点")
            return

        start_time, end_time = determine_time_window(args.vehicle_trace, accident, accident_center)
        print(f"复现时间窗口: {start_time:.2f}s 到 {end_time:.2f}s")

        # 步骤3: 筛选相关车辆
        vehicle_data = filter_vehicles(args.vehicle_trace, accident, accident_center, start_time, end_time)
        if not vehicle_data:
            print("未找到相关车辆数据")
            return

        print(f"找到 {len(vehicle_data)} 辆相关车辆")

        # 步骤4: 复现事故
        replay_accident(vehicle_data, start_time, end_time, accident)

    finally:
        # 关闭 TraCI
        try:
            traci.close(False)
        except Exception:
            pass


if __name__ == "__main__":
    main()
