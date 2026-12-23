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

        # === 新增：获取自车纵向位置 ===
        ego_pos = traci.vehicle.getLanePosition(ego_vehicle_id)

        # 获取左侧车辆
        left_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000010)
        if left_leaders and len(left_leaders) > 0:
            left_leaders_list = [v for v in left_leaders if traci.vehicle.getLanePosition(v[0]) >= ego_pos + 10]
            if left_leaders_list:
            # left_leaders_list = list(left_leaders)
                left_leaders_list.sort(key=lambda x: abs(x[1]))
                result["left"] = left_leaders_list[0][0]
                result["distances"]["left"] = left_leaders_list[0][1]

        # 获取右侧车辆
        right_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000011)
        if right_leaders and len(right_leaders) > 0:
            right_leaders_list = [v for v in right_leaders if traci.vehicle.getLanePosition(v[0]) >= ego_pos + 10]
            if right_leaders_list:
            # right_leaders_list = list(right_leaders)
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


class LaneChangeScenario:
    """右侧或左侧车辆强制变道场景"""

    def __init__(self, start_time=10, end_time=180):
        self.start_time = start_time
        self.end_time = end_time
        self.lane_change_done = False
        self.target_vehicle_id = None  # ===== ADD: 记录被选中制造风险的换道车 =====

    def execute(self, current_time, ego_vehicle_id="av_0"):
        if self.start_time <= current_time <= self.end_time and not self.lane_change_done:
            surrounding_vehicles = get_surrounding_vehicles_traci(ego_vehicle_id)

            # 先尝试右侧车
            if surrounding_vehicles['right'] is not None:
                right_vehicle_id = surrounding_vehicles['right']
                try:
                    traci.vehicle.setSpeedMode(right_vehicle_id, 0)
                    traci.vehicle.setLaneChangeMode(right_vehicle_id, 0b000000000000)
                    traci.vehicle.changeSublane(right_vehicle_id, 3.5)
                    traci.vehicle.setMaxSpeedLat(right_vehicle_id, 3.5)
                    traci.vehicle.setAcceleration(right_vehicle_id, -2, 3)
                    traci.vehicle.setColor(right_vehicle_id, (0, 255, 0))

                    self.target_vehicle_id = right_vehicle_id
                    print(f"强制 {right_vehicle_id} 向左变道")
                    self.lane_change_done = True
                    return True
                except Exception:
                    pass

            # 再尝试左侧车
            if surrounding_vehicles['left'] is not None:
                left_vehicle_id = surrounding_vehicles['left']
                try:
                    traci.vehicle.setSpeedMode(left_vehicle_id, 0)
                    traci.vehicle.setLaneChangeMode(left_vehicle_id, 0b000000000000)
                    traci.vehicle.changeSublane(left_vehicle_id, -3.5)
                    traci.vehicle.setMaxSpeedLat(left_vehicle_id, 3.5)
                    traci.vehicle.setAcceleration(left_vehicle_id, -2, 3)
                    traci.vehicle.setColor(left_vehicle_id, (0, 255, 0))

                    self.target_vehicle_id = left_vehicle_id
                    print(f"强制 {left_vehicle_id} 向右变道")
                    self.lane_change_done = True
                    return True
                except Exception:
                    pass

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
                traci.vehicle.setLaneChangeMode(self.front_vehicle_id, 0)  # 关闭换道模型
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

COLLISION_TO_SHOULDER_LANE = {
    "-2_1": "-2_0",
    "-2_2": "-2_0",
    "-2_3": "-2_0",

    "-4_1": "-4_0",
    "-4_2": "-4_0",
    "-4_3": "-4_0",
}

def move_to_target_lane(vid, current_lane_id, pos0):
    """
    根据碰撞时所在车道，把车移到目标应急车道。
    使用 moveTo(vehID, laneID, pos)。
    """
    target_lane = COLLISION_TO_SHOULDER_LANE.get(current_lane_id)
    if target_lane is None:
        print(f"[WARN] 车 {vid} 当前车道 {current_lane_id} 没有配置目标车道")
        return False

    try:
        target_len = traci.lane.getLength(target_lane)
        pos0 = max(0.0, min(pos0, max(0.0, target_len - 0.1)))

        traci.vehicle.moveTo(vid, target_lane, pos0)
        print(f"[INFO] {vid}: {current_lane_id} -> {target_lane} @ pos={pos0:.2f}")
        return True

    except Exception as e:
        print(f"[ERROR] 移动车辆 {vid} 到 {target_lane} 失败: {e}")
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
        self.timeout = 1.0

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
                traci.init(
                    host=self.host,
                    port=self.port,
                    numRetries=10,
                )

                traci.setOrder(self.client_order)
                self.connected = True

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
            self.spawned_actors.clear()
            self.destroyed_actors.clear()

            prev_vehicles = set(traci.vehicle.getIDList())
            traci.simulationStep()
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

        self.connected = False

# ==================================================================================================
# -- select av_0 -------------------------------------------------------------------------------
# ==================================================================================================
def select_av0(current_time):
    """
    从正常交通流中选择满足条件的 av_0：
    - 排除内部连接道路上的车辆（如 ':' 开头）；
    - 排除应急车道上的车辆；
    - 尽量选择周围存在交互车辆的车辆；
    返回 av_0 的 ID，若无则返回 None。
    """
    all_vehicles = traci.vehicle.getIDList()
    candidates = []

    for veh_id in all_vehicles:
        try:
            road_id = traci.vehicle.getRoadID(veh_id)
            lane_id = traci.vehicle.getLaneID(veh_id)
            speed = traci.vehicle.getSpeed(veh_id)
            distance = traci.vehicle.getDistance(veh_id)

            if road_id.startswith(":"):
                continue
            if lane_id == "-2_0" or lane_id == "-4_0":
                continue
            if speed <= 1.0:
                continue
            if distance < 100:
                continue

            surrounding = get_surrounding_vehicles_traci(veh_id)
            if (surrounding["front"] is not None or
                surrounding["left"] is not None or
                surrounding["right"] is not None):
                candidates.append(veh_id)

        except traci.TraCIException:
            continue

    if candidates:
        selected_veh = random.choice(candidates)
        traci.vehicle.setColor(selected_veh, (0, 0, 255))
        selected_veh_speed = traci.vehicle.getSpeed(selected_veh)
        traci.vehicle.setSpeedMode(selected_veh, 0)
        traci.vehicle.setLaneChangeMode(selected_veh, 0)
        traci.vehicle.setSpeed(selected_veh, selected_veh_speed +3)
        print(f"随机选定自车 av_0: {selected_veh}")
        return selected_veh

    return None

# ==================================================================================================
# -- 风险研判 -------------------------------------------------------------------------------
# ==================================================================================================
def detect_ttc_risk_vehicles_simple(ttc_threshold):
    """
    简化版TTC风险检测：仅当TTC < 阈值时判定为风险
    返回格式: [(ego_id, front_id, ttc), ...]
    """
    risk_vehicles = []

    for ego_id in traci.vehicle.getIDList():
        leader_info = traci.vehicle.getLeader(ego_id, 100)
        if leader_info is None:
            continue

        front_id, gap = leader_info

        try:
            ego_speed = traci.vehicle.getSpeed(ego_id)
            leader_speed = traci.vehicle.getSpeed(front_id)

            if ego_speed <= 0 or leader_speed < 0:
                continue

            relative_speed = ego_speed - leader_speed

            if relative_speed <= 0:
                continue

            ttc = gap / relative_speed

            if ttc <= 0 or ttc > 100:
                continue

            if ttc < ttc_threshold:
                risk_vehicles.append((ego_id, front_id, ttc))

        except traci.TraCIException:
            continue

    return risk_vehicles

# ==================================================================================================
# -- 风险干预 -------------------------------------------------------------------------------
# ==================================================================================================
class RedInterveneController:
    def __init__(self, release_after=3.0):
        self.release_after = release_after
        self.release_at = {}

    def _is_red(self, vid):
        try:
            c = traci.vehicle.getColor(vid)
            return len(c) >= 3 and c[0] >= 250 and c[1] <= 5 and c[2] <= 5
        except traci.TraCIException:
            return False

    def apply(self, vid, current_time):
        t_release = self.release_at.get(vid)
        if t_release is not None and current_time >= t_release:
            try:
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setColor(vid, (255, 255, 0))
            except traci.TraCIException:
                pass
            self.release_at.pop(vid, None)
            return

        if self._is_red(vid) and vid not in self.release_at:
            try:
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setTau(vid, 0.3)
                traci.vehicle.setMinGap(vid, 2.5)
                traci.vehicle.setDecel(vid, 4.5)
                traci.vehicle.setLaneChangeMode(vid, 597)
                self.release_at[vid] = current_time + self.release_after
            except traci.TraCIException:
                pass

# ==================================================================================================
# -- 仿真运行 -------------------------------------------------------------------------------
# ==================================================================================================
def main():
    """移除前方两车碰撞前提后的主函数"""
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s [%(levelname)s] %(message)s',
        datefmt='%H:%M:%S'
    )

    SIMULATION = SumoClient(
        host="localhost",
        port=52057,
        client_order=2,
        num_retries=30,
    )

    if not SIMULATION.connected:
        logging.critical("无法连接 SUMO 服务，程序退出")
        return

    av0_vehicle = None
    current_risk_scenario = None

    CYCLE_PERIOD_T = 10.0
    ACTIVE_DURATION_T = 7.0
    TTC_CHECK_PERIOD = 1.0

    last_selection_time = -1e9
    last_ttc_check_time = -1e9

    collided = {}
    controller = RedInterveneController()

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

        while SIMULATION.connected and traci.simulation.getTime() < 180.0:
            current_time = traci.simulation.getTime()

            # # 1. TTC 风险研判（只关注当前 av_0）
            # if av0_vehicle and current_time > 20 and (current_time - last_ttc_check_time) >= TTC_CHECK_PERIOD:
            #     last_ttc_check_time = current_time
            #     risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=2.5)
            #
            #     for ego_id, front_id, ttc in risky_pairs:
            #         if ego_id == av0_vehicle:
            #             logging.warning(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

            # 2. 执行危险场景
            if av0_vehicle and current_risk_scenario:
                if isinstance(current_risk_scenario, LaneChangeScenario):
                    current_risk_scenario.execute(
                        current_time,
                        ego_vehicle_id=av0_vehicle
                    )
                else:
                    current_risk_scenario.execute(current_time)

            # ===== 风险评估：记录本轮风险目标/红车/碰撞信息 =====
            # 1) 记录“被选中制造风险的车辆ID”
            if av0_vehicle and current_risk_scenario and eval_risk_target_id is None:
                if isinstance(current_risk_scenario, FrontVehicleSlowdownScenario):
                    if current_risk_scenario.front_vehicle_id:
                        eval_risk_target_id = current_risk_scenario.front_vehicle_id
                elif isinstance(current_risk_scenario, LaneChangeScenario):
                    if getattr(current_risk_scenario, "target_vehicle_id", None):
                        eval_risk_target_id = current_risk_scenario.target_vehicle_id

            # 2) 自车首次变红时，记录当时前车ID
            if av0_vehicle and (not eval_red_triggered) and controller._is_red(av0_vehicle):
                eval_red_triggered = True
                try:
                    eval_front_at_red = get_surrounding_vehicles_traci(av0_vehicle).get("front")
                except Exception:
                    eval_front_at_red = None

            # 3) 记录 av0 的碰撞对象及“碰撞前是否同车道”（只记第一次）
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
                                    eval_collision_same_lane = (
                                        traci.vehicle.getLaneID(av0_vehicle) ==
                                        traci.vehicle.getLaneID(other)
                                    )
                            except Exception:
                                eval_collision_same_lane = False
                            break
                except Exception:
                    pass

            # 3. 自车过期判定
            if av0_vehicle and (current_time - last_selection_time) >= ACTIVE_DURATION_T:
                # ===== 风险评估：在释放/清理 av0_vehicle 之前统计本轮结果 =====
                try:
                    av0_speed_now = traci.vehicle.getSpeed(av0_vehicle)
                except Exception:
                    av0_speed_now = 0.0

                stopped = abs(av0_speed_now) < 0.1

                # 情况1/2：自车曾变红，且红车时刻的前车 == 被选中制造风险的车辆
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

                # 情况3：未变红，但发生碰撞；且撞到的是被选中制造风险的换道车，且碰撞前同车道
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

                # 达到 50 个有效风险事件后给出架构评分
                if (not arch_score_reported) and effective_risk_events >= 50:
                    arch_score = score / float(effective_risk_events)
                    logging.info(
                        f"[EVAL] ===== 安全保障架构评分: {arch_score:.3f} "
                        f"(score={score}, effective={effective_risk_events}) ====="
                    )
                    arch_score_reported = True

                # 清理本轮评估状态
                eval_red_triggered = False
                eval_front_at_red = None
                eval_risk_target_id = None
                eval_risk_type = None
                eval_collision_other = None
                eval_collision_same_lane = False

                # ---- 原有过期释放逻辑 ----
                try:
                    traci.vehicle.setSpeedMode(av0_vehicle, -1)
                    traci.vehicle.setSpeed(av0_vehicle, -1)
                    traci.vehicle.setLaneChangeMode(av0_vehicle, -1)
                    traci.vehicle.setColor(av0_vehicle, (255, 255, 0))
                except Exception:
                    pass

                av0_vehicle = None
                current_risk_scenario = None

            # 4. 周期性选择新自车（不再依赖事故场景）
            if current_time > 20 and (current_time - last_selection_time) >= CYCLE_PERIOD_T:
                new_av0 = select_av0(current_time)
                if new_av0:
                    av0_vehicle = new_av0
                    last_selection_time = current_time
                    logging.info(f"选定自车: {av0_vehicle} @ t={current_time:.1f}s")

                    try:
                        surrounding = get_surrounding_vehicles_traci(av0_vehicle)

                        # 优先分配换道场景
                        if surrounding["left"] is not None or surrounding["right"] is not None:
                            current_risk_scenario = LaneChangeScenario(
                                start_time=current_time,
                                end_time=current_time + 30
                            )
                            eval_risk_type = "lane_change"
                            logging.info(f"自车 {av0_vehicle} 侧方存在车辆，分配换道场景")

                        elif surrounding["front"] is not None:
                            current_risk_scenario = FrontVehicleSlowdownScenario(
                                ego_vehicle_id=av0_vehicle,
                                start_time=current_time,
                                end_time=current_time + 30
                            )
                            eval_risk_type = "slowdown"
                            logging.info(f"自车 {av0_vehicle} 前方存在车辆，分配前车减速场景")

                        else:
                            current_risk_scenario = None
                            eval_risk_type = None
                            logging.info(f"自车 {av0_vehicle} 周围无合适交互车辆，本周期不分配风险场景")

                        # ===== 风险评估：初始化本轮(av0有效期内)记录 =====
                        eval_red_triggered = False
                        eval_front_at_red = None
                        eval_risk_target_id = None
                        eval_collision_other = None
                        eval_collision_same_lane = False

                        try:
                            traci.gui.trackVehicle("View #0", av0_vehicle)
                            traci.gui.setZoom("View #0", 2000.0)
                        except Exception:
                            pass

                    except Exception as e:
                        logging.error(f"分配场景时出错: {str(e)}")
                        av0_vehicle = None
                        current_risk_scenario = None

            # ===== 碰撞检测与“原地0.1秒 + 移到应急车道 + 变白” =====
            sim_t = traci.simulation.getTime()

            for c in traci.simulation.getCollisions():
                vids = [getattr(c, "collider", None),
                        getattr(c, "victim", None) or getattr(c, "collidee", None)]

                for vid in set(v for v in vids if v):
                    if vid in traci.vehicle.getIDList():
                        try:
                            if vid not in collided:
                                collided[vid] = [sim_t, traci.vehicle.getLanePosition(vid), False]

                            t0, pos0, moved = collided[vid]

                            traci.vehicle.setSpeedMode(vid, 0)
                            traci.vehicle.setLaneChangeMode(vid, 0)
                            traci.vehicle.setSpeed(vid, 0)

                            if (not moved) and (sim_t - t0 >= 0.1):
                                current_lane_id = traci.vehicle.getLaneID(vid)

                                ok = move_to_target_lane(vid, current_lane_id, pos0)
                                if ok:
                                    try:
                                        traci.vehicle.setColor(vid, (255, 255, 255))
                                        traci.vehicle.changeSublane(vid, -3.5)
                                    except Exception as e:
                                        print(f"[WARN] 车辆 {vid} 变白失败: {e}")
                                    collided[vid][2] = True

                        except Exception as e:
                            print(f"[ERROR] 碰撞即时处理失败 {vid}: {e}")

            for vid, (t0, pos0, moved) in list(collided.items()):
                if vid not in traci.vehicle.getIDList():
                    collided.pop(vid, None)
                    continue

                if moved:
                    continue

                try:
                    traci.vehicle.setSpeedMode(vid, 0)
                    traci.vehicle.setLaneChangeMode(vid, 0)
                    traci.vehicle.setSpeed(vid, 0)

                    if sim_t - t0 >= 1.0:
                        current_lane_id = traci.vehicle.getLaneID(vid)

                        ok = move_to_target_lane(vid, current_lane_id, pos0)
                        if ok:
                            try:
                                traci.vehicle.setColor(vid, (255, 255, 255))
                                traci.vehicle.changeSublane(vid, -3.5)
                            except Exception as e:
                                print(f"[WARN] 车辆 {vid} 变白失败: {e}")
                            collided[vid][2] = True

                except Exception as e:
                    print(f"[ERROR] 碰撞延迟处理失败 {vid}: {e}")

            if not SIMULATION.tick():
                logging.warning(f"仿真步推进失败 @ t={current_time:.2f}s")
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
        if 'SIMULATION' in locals() and SIMULATION is not None:
            SIMULATION.close()
        else:
            logging.debug("客户端未初始化，跳过关闭")


if __name__ == "__main__":
    main()

# sumo-gui -c simulation.sumocfg --remote-port 9999 --num-clients 1 --lateral-resolution 0.25
# 开启次车道才能有效果
