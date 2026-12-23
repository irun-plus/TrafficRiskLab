# -*- coding: utf-8 -*-
"""
OMNeT++ 推进时间步（通过外部 SUMO remote-port + traci），同时按 CSV 强制回放风险轨迹；
当车辆在 OMNeT++ 应用层被标红（RGB≈(255,0,0)）后：
- 立即停止对该车进行 moveToXY/setSpeed 强制回放（避免覆盖干预）
- 红色维持 release_after 秒，到点后变黄并 setSpeed(-1) 交回 SUMO 默认纵向模型
  （是否回到 CSV 强制回放可由 return_to_replay 控制，默认 False：不再回放该车）

用法示例（外部启动 SUMO）：
sumo-gui -c simulation.sumocfg --remote-port 51404 --num-clients 1 --step-length 0.01 --lateral-resolution 0.25

然后运行本脚本（连接外部 SUMO，不会自己启动 SUMO）：
python replay_with_omnet_tick.py --vehicle-trace sumo_data/vehicle_trace_xxx.csv --collision-trace sumo_data/collisions_xxx.csv --collisions_number 0 --step-length 0.01

注意：
- step-length 必须与 CSV 采样步长一致（你的是 0.01）
- 本脚本不会调用 traci.simulationStep()，只通过 SumoClient.tick() 推进（保持“OMNeT++ master”假设）
"""

import argparse
import csv
import logging
import math
import time
from collections import defaultdict

import traci  # pylint: disable=import-error


# =========================
# 全局常量
# =========================
SIMULATION_STEP = 0.01
BUFFER_TIME = 2.0


# =========================
# 工具函数：CSV/筛选逻辑（复用你的原逻辑）
# =========================
def calculate_distance(x1, y1, x2, y2):
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


def load_accident_data(collision_file):
    accidents = []
    with open(collision_file, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            accidents.append(
                {
                    "timestamp": float(row["timestamp"]),
                    "vehicle1": row["vehicle1"],
                    "vehicle2": row["vehicle2"],
                }
            )
    return sorted(accidents, key=lambda x: x["timestamp"])


def get_accident_center(vehicle_file, accident):
    vid1, vid2 = accident["vehicle1"], accident["vehicle2"]
    accident_time = accident["timestamp"]
    positions = {vid1: None, vid2: None}

    with open(vehicle_file, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row["vehicle_id"]
            if vid in (vid1, vid2):
                timestamp = float(row["timestamp"])
                if abs(timestamp - accident_time) < SIMULATION_STEP:
                    positions[vid] = (float(row["x"]), float(row["y"]))

            if positions[vid1] and positions[vid2]:
                break

    if positions[vid1] and positions[vid2]:
        center_x = (positions[vid1][0] + positions[vid2][0]) / 2
        center_y = (positions[vid1][1] + positions[vid2][1]) / 2
        return (center_x, center_y)
    return None


def determine_time_window(vehicle_file, accident, accident_center):
    vid1, vid2 = accident["vehicle1"], accident["vehicle2"]
    accident_time = accident["timestamp"]
    vehicle_trajectories = defaultdict(list)
    min_start_time = float("inf")

    with open(vehicle_file, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row["vehicle_id"]
            if vid in (vid1, vid2):
                timestamp = float(row["timestamp"])
                x, y = float(row["x"]), float(row["y"])
                vehicle_trajectories[vid].append((timestamp, x, y))

    for vid, trajectory in vehicle_trajectories.items():
        trajectory.sort(key=lambda x: x[0])
        for ts, x, y in trajectory:
            if ts > accident_time:
                break
            dist = calculate_distance(x, y, accident_center[0], accident_center[1])
            if dist <= 100:
                min_start_time = min(min_start_time, ts)
                break

    if min_start_time == float("inf"):
        min_start_time = accident_time - 10.0

    return min_start_time, accident_time + BUFFER_TIME


def filter_vehicles(vehicle_file, accident, accident_center, start_time, end_time):
    target_vehicles = {accident["vehicle1"], accident["vehicle2"]}
    all_vehicle_data = defaultdict(list)
    relevant_vehicles = set()

    # pass1：识别事故车 + 100m 内车辆
    with open(vehicle_file, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row["vehicle_id"]
            timestamp = float(row["timestamp"])
            if start_time <= timestamp <= end_time:
                x, y = float(row["x"]), float(row["y"])
                if (vid in target_vehicles) or (
                    calculate_distance(x, y, accident_center[0], accident_center[1]) <= 100
                ):
                    relevant_vehicles.add(vid)

    # pass2：收集轨迹
    with open(vehicle_file, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            vid = row["vehicle_id"]
            if vid in relevant_vehicles:
                timestamp = float(row["timestamp"])
                if start_time <= timestamp <= end_time:
                    all_vehicle_data[vid].append(
                        {
                            "timestamp": timestamp,
                            "x": float(row["x"]),
                            "y": float(row["y"]),
                            "speed": float(row["speed"]),
                            "angle": float(row["angle"]),
                            "lane_id": row["lane_id"],
                            "edge_id": row["edge_id"],
                            "vType": row["vType"],
                        }
                    )

    for vid in all_vehicle_data:
        all_vehicle_data[vid].sort(key=lambda p: p["timestamp"])

    return all_vehicle_data


# =========================
# 外部 SUMO 安全连接客户端（基于你提供的 SumoClient，修复 timeout 缺失）
# =========================
class SumoClient:
    def __init__(self, host="localhost", port=9999, client_order=2, num_retries=30, timeout=0.5):
        self.host = host
        self.port = port
        self.client_order = client_order
        self.num_retries = num_retries
        self.timeout = timeout
        self.connected = False

        self.spawned_actors = set()
        self.destroyed_actors = set()
        self._connect()

    def _connect(self):
        logging.info(f"尝试连接 SUMO 服务. Host: {self.host} Port: {self.port}")

        for attempt in range(self.num_retries):
            try:
                traci.init(host=self.host, port=self.port, numRetries=10)
                traci.setOrder(self.client_order)

                self.connected = True
                version = traci.getVersion()
                try:
                    delta = traci.simulation.getDeltaT()
                except Exception:
                    delta = None
                logging.info(
                    f"成功连接 SUMO! 版本: {version[0]}.{version[1]} | "
                    f"DeltaT: {delta} | 客户端顺序: #{self.client_order}"
                )
                return True

            except traci.exceptions.TraCIException as e:
                logging.warning(
                    f"连接尝试 #{attempt + 1}/{self.num_retries} 失败: {str(e)}. "
                    f"等待 {self.timeout:.1f}s 后重试..."
                )
                time.sleep(self.timeout)
            except ConnectionRefusedError:
                logging.warning(
                    f"连接被拒绝 #{attempt + 1}/{self.num_retries}. "
                    f"SUMO 服务是否已启动? 等待 {self.timeout:.1f}s..."
                )
                time.sleep(self.timeout)

        logging.error("耗尽所有重试次数，无法连接 SUMO 服务")
        return False

    def tick(self):
        if not self.connected:
            logging.error("未连接到 SUMO，无法推进仿真")
            return False

        try:
            self.spawned_actors.clear()
            self.destroyed_actors.clear()

            prev_vehicles = set(traci.vehicle.getIDList())

            # 关键：推进一步（在“OMNeT++ master”模式中，这是唯一推进点）
            traci.simulationStep()

            current_vehicles = set(traci.vehicle.getIDList())
            self.spawned_actors = current_vehicles - prev_vehicles
            self.destroyed_actors = prev_vehicles - current_vehicles
            return True

        except traci.exceptions.FatalTraCIError as e:
            msg = str(e).lower()
            if "connection closed" in msg or "not connected" in msg:
                logging.error("SUMO 连接意外断开")
                self.connected = False
            else:
                logging.error(f"TraCI 严重错误: {str(e)}")
            return False
        except Exception as e:
            logging.error(f"未知错误: {str(e)}")
            return False

    def close(self):
        if not self.connected:
            logging.debug("尝试关闭未连接的客户端，跳过操作")
            return
        try:
            traci.close()
            logging.info("已安全断开 SUMO 连接")
        except Exception as e:
            logging.warning(f"关闭连接异常（可忽略）: {str(e)}")
        self.connected = False


# =========================
# 红车干预控制器（红车停止回放）
# =========================
class RedInterveneController:
    def __init__(self, release_after=3.0, return_to_replay=False):
        self.release_after = release_after
        self.return_to_replay = return_to_replay
        self.release_at = {}      # vid -> time
        self.intervened = set()   # 关键：这些车将不再被回放器覆盖

    def _is_red(self, vid):
        try:
            c = traci.vehicle.getColor(vid)
            return len(c) >= 3 and c[0] >= 250 and c[1] <= 5 and c[2] <= 5
        except traci.TraCIException:
            return False

    def is_intervened(self, vid):
        return vid in self.intervened

    def apply(self, vid, current_time):
        # 到点释放
        t_release = self.release_at.get(vid)
        if t_release is not None and current_time >= t_release:
            try:
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setColor(vid, (255, 255, 0))
            except traci.TraCIException:
                pass

            self.release_at.pop(vid, None)
            if self.return_to_replay:
                self.intervened.discard(vid)
            return

        # 红了就登记干预一次
        if self._is_red(vid) and vid not in self.release_at:
            self.release_at[vid] = current_time + self.release_after
            self.intervened.add(vid)


# =========================
# 回放：dummy_route + 每步 moveToXY/setSpeed（不推进时间）
# =========================
def ensure_dummy_route():
    try:
        edge_list = traci.edge.getIDList()
        if not edge_list:
            logging.error("SUMO 中没有可用 edge，无法创建 dummy_route")
            return False
        if "dummy_route" not in traci.route.getIDList():
            traci.route.add("dummy_route", [edge_list[0]])
            logging.info(f"创建 dummy_route 使用边: {edge_list[0]}")
        else:
            logging.info("复用已存在 dummy_route")
        return True
    except traci.TraCIException as e:
        logging.error(f"创建 dummy_route 失败: {e}")
        return False


def replay_step(vehicle_data, created_vehicles, current_time, controller, sim_step, match_threshold=100):
    """
    保持你原 replay_accident 的逻辑：
    - 第一次出现时间附近 add 车辆
    - 每步找 closest_point（扫描整条轨迹）
    - min_diff < sim_step 则 moveToXY + setSpeed
    变化：
    - 不调用 simulationStep（由 SumoClient.tick 推进）
    - 红车/干预车：直接跳过，避免覆盖干预
    """
    for vehicle_id, trajectory in vehicle_data.items():
        if controller.is_intervened(vehicle_id):
            continue

        # 1) add（第一次出现）
        if vehicle_id not in created_vehicles:
            first_point = None
            for point in trajectory:
                if point["timestamp"] >= current_time - sim_step:
                    first_point = point
                    break

            if first_point and first_point["timestamp"] <= current_time + sim_step:
                try:
                    lane_parts = first_point["lane_id"].split("_")
                    lane_index = int(lane_parts[-1]) if len(lane_parts) > 1 else 0

                    traci.vehicle.add(
                        vehID=vehicle_id,
                        routeID="dummy_route",
                        depart="now",
                        departPos=0,
                        departSpeed=0,
                        departLane=lane_index,
                        typeID=first_point["vType"],
                    )
                    created_vehicles.add(vehicle_id)
                except traci.TraCIException:
                    pass

        # 2) move（每步摆位）
        if vehicle_id in created_vehicles:
            closest_point = None
            min_diff = float("inf")

            for point in trajectory:
                time_diff = abs(point["timestamp"] - current_time)
                if time_diff < min_diff:
                    min_diff = time_diff
                    closest_point = point

            if closest_point and min_diff < sim_step:
                try:
                    lane_parts = closest_point["lane_id"].split("_")
                    edge_id = lane_parts[0]
                    lane_index = int(lane_parts[-1]) if len(lane_parts) > 1 else 0

                    traci.vehicle.moveToXY(
                        vehicle_id,
                        edge_id,
                        lane_index,
                        closest_point["x"],
                        closest_point["y"],
                        closest_point["angle"],
                        keepRoute=2,
                        matchThreshold=match_threshold,
                    )
                    traci.vehicle.setSpeed(vehicle_id, closest_point["speed"])
                except traci.TraCIException:
                    pass


# =========================
# 主程序：连接外部 SUMO + 筛选轨迹 + OMNeT++ tick 推进 + 每步回放 + 红车停止回放
# =========================
def main():
    global SIMULATION_STEP

    parser = argparse.ArgumentParser()
    parser.add_argument("--host", type=str, default="localhost")
    parser.add_argument("--port", type=int, default=63760)
    parser.add_argument("--client-order", type=int, default=2)
    parser.add_argument("--num-retries", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=0.5)

    parser.add_argument("--step-length", type=float, default=0.01, help="SUMO step-length / CSV 采样步长")
    parser.add_argument(
        "--vehicle-trace",
        type=str,
        default="sumo_data/vehicle_trace.csv",
        help="车辆轨迹CSV文件"
    )

    parser.add_argument(
        "--collision-trace",
        type=str,
        default="sumo_data/collisions.csv",
        help="事故记录CSV文件"
    )

    parser.add_argument("--collisions_number", type=int, default=3, help="选择第几个碰撞事故(从0开始)")

    parser.add_argument("--release-after", type=float, default=3.0, help="红车维持时间（秒）")
    parser.add_argument(
        "--return-to-replay",
        action="store_true",
        help="干预释放后是否回到 CSV 强制回放（默认不回）",
    )

    parser.add_argument("--end-time", type=float, default=None, help="强制仿真结束时间（可选）")
    args = parser.parse_args()

    SIMULATION_STEP = float(args.step_length)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )

    SIMULATION = SumoClient(
        host=args.host,
        port=args.port,
        client_order=args.client_order,
        num_retries=args.num_retries,
        timeout=args.timeout,
    )
    if not SIMULATION.connected:
        logging.critical("无法连接 SUMO 服务，程序退出")
        return

    try:
        # 1) 加载事故数据
        accidents = load_accident_data(args.collision_trace)
        if not accidents:
            logging.critical("未找到事故数据")
            return

        if args.collisions_number < 0 or args.collisions_number >= len(accidents):
            logging.critical(
                f"collisions_number 越界：共有 {len(accidents)} 条事故记录，你给的是 {args.collisions_number}"
            )
            return

        accident = accidents[args.collisions_number]
        logging.info(f"复现事故发生在 {accident['timestamp']:.2f} 秒")
        logging.info(f"涉及车辆: {accident['vehicle1']} 和 {accident['vehicle2']}")

        # 2) 动态确定事故中心点和时间窗口（复用原逻辑）
        center = get_accident_center(args.vehicle_trace, accident)
        if not center:
            logging.critical("无法确定事故中心点")
            return

        start_time, end_time = determine_time_window(args.vehicle_trace, accident, center)
        if args.end_time is not None:
            end_time = float(args.end_time)
        logging.info(f"复现时间窗口: {start_time:.2f}s 到 {end_time:.2f}s")

        # 3) 筛选相关车辆（复用原逻辑）
        vehicle_data = filter_vehicles(args.vehicle_trace, accident, center, start_time, end_time)
        if not vehicle_data:
            logging.critical("未找到相关车辆数据")
            return
        logging.info(f"找到 {len(vehicle_data)} 辆相关车辆（事故车+100m）")

        # 4) dummy route
        if not ensure_dummy_route():
            logging.critical("dummy_route 准备失败")
            return

        controller = RedInterveneController(
            release_after=args.release_after,
            return_to_replay=args.return_to_replay,
        )
        created_vehicles = set()

        logging.info("开始仿真循环（由 OMNeT++ tick 推进）...")

        # ===== 快进到 start_time（不回放、不干预）=====
        logging.info(f"快进到 start_time = {start_time:.2f}s ...")
        while SIMULATION.connected and traci.simulation.getTime() < start_time:
            if not SIMULATION.tick():
                logging.error("快进阶段推进失败")
                SIMULATION.close()
                return
        logging.info(f"已到达 start_time = {traci.simulation.getTime():.2f}s")

        # 主循环：不在这里 traci.simulationStep()，只用 SIMULATION.tick()
        while SIMULATION.connected and traci.simulation.getTime() < end_time:
            current_time = traci.simulation.getTime()

            if current_time >= start_time:
                # 先更新红车状态，让红车立刻停止被回放覆盖
                for vid in traci.vehicle.getIDList():
                    controller.apply(vid, current_time)

                # 回放当前时刻（跳过红车/干预车）
                replay_step(
                    vehicle_data=vehicle_data,
                    created_vehicles=created_vehicles,
                    current_time=current_time,
                    controller=controller,
                    sim_step=SIMULATION_STEP,
                    match_threshold=100,
                )

            # 推进一步（唯一推进点）
            if not SIMULATION.tick():
                logging.warning(f"仿真步推进失败 @ t={current_time:.2f}s")
                if not SIMULATION._connect():
                    logging.critical("无法恢复连接，退出仿真")
                    break

        logging.info("仿真结束")

    except KeyboardInterrupt:
        logging.info("用户中断仿真")
    except Exception as e:
        logging.exception(f"严重错误: {str(e)}")
    finally:
        SIMULATION.close()


if __name__ == "__main__":
    main()
