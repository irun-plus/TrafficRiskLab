#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
risk_sumo_carla.py
# 启动方式 python risk_sumo_carla.py inputs/scene5/simulation.sumo.cfg --sumo-host 127.0.0.1 --sumo-port 54317 --client-order 2 --step-length 0.05 --tls-manager none --sync-vehicle-color
查看carla端口： netstat -ano | findstr :2000
关闭多余端口： taskkill /PID 9888 /F
把原来的 risk_try7.py 改造成“像 replay_accident.py 一样”的 SUMO-CARLA 联合仿真脚本。

使用方式：
1. OMNeT++/Veins 启动 SUMO，作为 TraCI client 1。
2. 本脚本连接同一个 SUMO TraCI 端口，作为 TraCI client 2。
3. 本脚本内部同时执行风险逻辑，并把 SUMO 车辆同步到 CARLA。

典型命令：
python risk_sumo_carla.py inputs/scene5/simulation_carla.sumo.cfg ^
  --sumo-host 127.0.0.1 ^
  --sumo-port 54317 ^
  --client-order 2 ^
  --step-length 0.01 ^
  --tls-manager none

注意：
- 如果由 OMNeT++/sumo-launchd 启动 SUMO，--sumo-port 要填写 launchd 输出中的
  "Starting SUMO ... on port XXXXX" 的 XXXXX。
- 使用本脚本后，不要再单独运行原 risk_try7.py。
- SUMO 配置里 num-clients 通常应为 2：
    client 1 = OMNeT++/Veins
    client 2 = 本脚本
"""

# ==================================================================================================
# imports
# ==================================================================================================

import argparse
import glob
import logging
import math
import os
import random
import sys
import time

# ==================================================================================================
# find carla module
# ==================================================================================================

try:
    sys.path.append(
        glob.glob('../../PythonAPI/carla/dist/carla-*%d.%d-%s.egg' %
                  (sys.version_info.major, sys.version_info.minor,
                   'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

# ==================================================================================================
# find traci module
# ==================================================================================================

if 'SUMO_HOME' in os.environ:
    sys.path.append(os.path.join(os.environ['SUMO_HOME'], 'tools'))
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")

import traci  # pylint: disable=wrong-import-position,import-error
import carla  # pylint: disable=wrong-import-position,import-error

# ==================================================================================================
# SUMO-CARLA integration imports
# ==================================================================================================

from sumo_integration.bridge_helper import BridgeHelper  # pylint: disable=wrong-import-position
from sumo_integration.carla_simulation import CarlaSimulation  # pylint: disable=wrong-import-position
from sumo_integration.constants import INVALID_ACTOR_ID  # pylint: disable=wrong-import-position
from sumo_integration.sumo_simulation import SumoSimulation, SumoActor, SumoActorClass
from run_synchronization import SimulationSynchronization  # pylint: disable=wrong-import-position


# ==================================================================================================
# risk scene helpers from risk_try7.py
# ==================================================================================================

def get_surrounding_vehicles_traci(ego_vehicle_id, dist=100):
    """获取指定车辆周围前后左右最近的车辆ID及距离。"""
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
        leader_info = traci.vehicle.getLeader(ego_vehicle_id, dist)
        if leader_info is not None and leader_info[0] != "":
            result["front"] = leader_info[0]
            result["distances"]["front"] = leader_info[1]

        follower_info = traci.vehicle.getFollower(ego_vehicle_id, dist)
        if follower_info is not None and follower_info[0] != "":
            result["rear"] = follower_info[0]
            result["distances"]["rear"] = follower_info[1]

        ego_pos = traci.vehicle.getLanePosition(ego_vehicle_id)

        left_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000010)
        if left_leaders:
            left_leaders_list = [
                v for v in left_leaders
                if traci.vehicle.getLanePosition(v[0]) >= ego_pos + 10
            ]
            if left_leaders_list:
                left_leaders_list.sort(key=lambda x: abs(x[1]))
                result["left"] = left_leaders_list[0][0]
                result["distances"]["left"] = left_leaders_list[0][1]

        right_leaders = traci.vehicle.getNeighbors(ego_vehicle_id, 0b00000011)
        if right_leaders:
            right_leaders_list = [
                v for v in right_leaders
                if traci.vehicle.getLanePosition(v[0]) >= ego_pos + 10
            ]
            if right_leaders_list:
                right_leaders_list.sort(key=lambda x: abs(x[1]))
                result["right"] = right_leaders_list[0][0]
                result["distances"]["right"] = right_leaders_list[0][1]

    except Exception as exc:
        logging.debug("获取周围车辆时出错: %s", exc)

    return result


def set_idm_parameters(vehicle_id, **kwargs):
    """为指定车辆设置IDM参数。"""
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
            except Exception as exc:
                logging.debug("设置车辆 %s 的IDM参数 %s 时出错: %s", vehicle_id, param, exc)


def find_close_vehicles(min_distance=20, min_road_distance=100):
    """寻找距离较近的两辆车，用于制造交通事故。"""
    vehicle_ids = traci.vehicle.getIDList()
    if len(vehicle_ids) < 2:
        return None, None

    filtered_vehicles = []
    for veh_id in vehicle_ids:
        try:
            road_distance = traci.vehicle.getDistance(veh_id)
            if road_distance >= min_road_distance:
                filtered_vehicles.append(veh_id)
        except Exception:
            continue

    if len(filtered_vehicles) < 2:
        return None, None

    ref_vehicle = random.choice(filtered_vehicles)
    ref_pos = traci.vehicle.getPosition(ref_vehicle)

    min_dist = float('inf')
    closest_vehicle = None

    for veh_id in filtered_vehicles:
        if veh_id == ref_vehicle:
            continue

        veh_pos = traci.vehicle.getPosition(veh_id)
        distance = math.sqrt((ref_pos[0] - veh_pos[0]) ** 2 + (ref_pos[1] - veh_pos[1]) ** 2)

        if distance < min_dist:
            min_dist = distance
            closest_vehicle = veh_id

    if min_dist < min_distance:
        return ref_vehicle, closest_vehicle

    return None, None


class AccidentScenario:
    """交通事故场景。"""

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
                traci.vehicle.setSpeedMode(veh1, 0)
                traci.vehicle.setSpeedMode(veh2, 0)
                traci.vehicle.setLaneChangeMode(veh1, 0)
                traci.vehicle.setLaneChangeMode(veh2, 0)
                traci.vehicle.setColor(veh1, (255, 255, 255))
                traci.vehicle.setColor(veh2, (255, 255, 255))
                traci.vehicle.moveTo(veh1, "-2_1", 1000)
                traci.vehicle.moveTo(veh2, "-2_1", 1010)

                logging.info("交通事故已创建: 车辆 %s 和 %s 发生碰撞", veh1, veh2)
                self.accident_created = True
                self.accident_vehicles = (veh1, veh2)
                return True

        if self.accident_created:
            for veh_id in self.accident_vehicles:
                if veh_id in traci.vehicle.getIDList():
                    traci.vehicle.setSpeed(veh_id, 0)

        return False


class LaneChangeScenario:
    """右侧/左侧车辆强制变道场景。"""

    def __init__(self, start_time=10, end_time=180):
        self.start_time = start_time
        self.end_time = end_time
        self.lane_change_done = False

    def execute(self, current_time, ego_vehicle_id="av_0", accident_vehicles=()):
        if self.start_time <= current_time <= self.end_time and not self.lane_change_done:
            surrounding_vehicles = get_surrounding_vehicles_traci(ego_vehicle_id)
            accident_set = set(accident_vehicles or ())

            if surrounding_vehicles['right'] is not None:
                right_vehicle_id = surrounding_vehicles['right']
                if right_vehicle_id not in accident_set:
                    traci.vehicle.setSpeedMode(right_vehicle_id, 0)
                    traci.vehicle.setLaneChangeMode(right_vehicle_id, 0)
                    traci.vehicle.setMaxSpeedLat(right_vehicle_id, 3.5)
                    traci.vehicle.changeSublane(right_vehicle_id, 3.5)
                    traci.vehicle.setAcceleration(right_vehicle_id, -2, 3)
                    traci.vehicle.setColor(right_vehicle_id, (0, 255, 0))
                    logging.info("强制 %s 向左变道", right_vehicle_id)
                    self.lane_change_done = True
                    return True

            if surrounding_vehicles['left'] is not None:
                left_vehicle_id = surrounding_vehicles['left']
                if left_vehicle_id not in accident_set:
                    traci.vehicle.setSpeedMode(left_vehicle_id, 0)
                    traci.vehicle.setLaneChangeMode(left_vehicle_id, 0)
                    traci.vehicle.setMaxSpeedLat(left_vehicle_id, 3.5)
                    traci.vehicle.changeSublane(left_vehicle_id, -3.5)
                    traci.vehicle.setAcceleration(left_vehicle_id, -2, 3)
                    traci.vehicle.setColor(left_vehicle_id, (0, 255, 0))
                    logging.info("强制 %s 向右变道", left_vehicle_id)
                    self.lane_change_done = True
                    return True

        return False


class FrontVehicleSlowdownScenario:
    """前车减速追尾风险场景。"""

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
                traci.vehicle.setLaneChangeMode(self.front_vehicle_id, 0)
                traci.vehicle.slowDown(
                    self.front_vehicle_id,
                    self.target_speed,
                    self.slowdown_duration
                )
                traci.vehicle.setColor(self.front_vehicle_id, (0, 255, 0))
                logging.info(
                    "前车减速: %s 从 %.1fm/s 减速至 %.1fm/s",
                    self.front_vehicle_id,
                    self.original_speed,
                    self.target_speed
                )
                self.slowdown_started = current_time
                self.slowdown_done = True
                return True

        if (self.slowdown_started is not None and
                current_time > self.slowdown_started + self.slowdown_duration and
                self.front_vehicle_id is not None and
                self.front_vehicle_id in traci.vehicle.getIDList()):
            traci.vehicle.setSpeed(self.front_vehicle_id, -1)
            logging.info("前车 %s 恢复自由行驶", self.front_vehicle_id)
            self.slowdown_started = None

        return False


def select_av0(accident_vehicles, current_time):
    """
    随机选择满足条件的 av_0：
    - 不是事故车；
    - 位于事故车所在道路，且在事故点后方。
    """
    del current_time

    if not accident_vehicles or len(accident_vehicles) < 2:
        return None

    try:
        acc_edge = traci.vehicle.getRoadID(accident_vehicles[0])
        pos1 = traci.vehicle.getLanePosition(accident_vehicles[0])
        pos2 = traci.vehicle.getLanePosition(accident_vehicles[1])
        accident_lane_pos = min(pos1, pos2)
    except Exception:
        return None

    all_vehicles = traci.vehicle.getIDList()
    accident_set = set(accident_vehicles)

    candidates = []
    for veh_id in all_vehicles:
        if veh_id in accident_set:
            continue

        try:
            veh_edge = traci.vehicle.getRoadID(veh_id)
            veh_lane_pos = traci.vehicle.getLanePosition(veh_id)
            veh_lane = traci.vehicle.getLaneID(veh_id)

            if (veh_edge == acc_edge and
                    accident_lane_pos - 300 < veh_lane_pos < accident_lane_pos - 200 and
                    veh_lane != "-2_1" and veh_lane != "-2_0"):
                candidates.append(veh_id)

        except Exception:
            continue

    if candidates:
        selected_veh = random.choice(candidates)
        traci.vehicle.setColor(selected_veh, (0, 0, 255))
        selected_veh_speed = traci.vehicle.getSpeed(selected_veh)
        traci.vehicle.setSpeedMode(selected_veh, 0)
        traci.vehicle.setLaneChangeMode(selected_veh, 0)
        traci.vehicle.setSpeed(selected_veh, selected_veh_speed)
        logging.info("随机选定自车 av_0: %s", selected_veh)
        return selected_veh

    return None


def detect_ttc_risk_vehicles_simple(ttc_threshold):
    """简化版TTC风险检测。"""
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

        except Exception:
            continue

    return risk_vehicles


class RedInterveneController:
    """对 OMNeT++ 标红车辆进行短时干预后释放。"""

    def __init__(self, release_after=3.0):
        self.release_after = release_after
        self.release_at = {}

    def _is_red(self, vid):
        try:
            c = traci.vehicle.getColor(vid)
            return len(c) >= 3 and c[0] >= 250 and c[1] <= 5 and c[2] <= 5
        except Exception:
            return False

    def apply(self, vid, current_time):
        t_release = self.release_at.get(vid)
        if t_release is not None and current_time >= t_release:
            try:
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setColor(vid, (255, 255, 0))
            except Exception:
                pass
            self.release_at.pop(vid, None)
            return

        if self._is_red(vid) and vid not in self.release_at:
            try:
                traci.vehicle.setSpeedMode(vid, -1)
                traci.vehicle.setLaneChangeMode(vid, -1)
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setTau(vid, 0.3)
                traci.vehicle.setMinGap(vid, 2.5)
                traci.vehicle.setDecel(vid, 4.5)
                traci.vehicle.setEmergencyDecel(vid, 9)

                self.release_at[vid] = current_time + self.release_after
            except Exception:
                pass


class RiskController:
    """
    原 risk_try7.py 主循环中的风险状态机。
    注意：这里不再连接 SUMO，也不再调用 traci.simulationStep()。
    SUMO 推进由 SimulationSynchronization.tick() 统一完成。
    """

    def __init__(self,
                 accident_start=10.0,
                 accident_end=180.0,
                 cycle_period=10.0,
                 active_duration=7.0,
                 ttc_check_period=1.0,
                 ttc_threshold=2.5,
                 gui_track=True):
        self.accident_scenario = AccidentScenario(start_time=accident_start, end_time=accident_end)
        self.av0_vehicle = None
        self.current_risk_scenario = None

        self.cycle_period = cycle_period
        self.active_duration = active_duration
        self.ttc_check_period = ttc_check_period
        self.ttc_threshold = ttc_threshold
        self.gui_track = gui_track

        self.last_selection_time = -1e9
        self.last_ttc_check_time = -1e9

        self.accident_edge = None
        self.accident_lane_pos = 0.0

        self.collided = {}
        self.red_controller = RedInterveneController()

    def before_step(self, current_time):
        """在 SUMO 推进一步之前执行风险控制命令。"""
        if self.accident_scenario.accident_created and self.accident_edge is None:
            try:
                veh1, veh2 = self.accident_scenario.accident_vehicles
                pos1 = traci.vehicle.getLanePosition(veh1)
                pos2 = traci.vehicle.getLanePosition(veh2)
                self.accident_lane_pos = min(pos1, pos2)
                self.accident_edge = traci.vehicle.getRoadID(veh1)
                logging.info("事故位置: %s @ %.1fm", self.accident_edge, self.accident_lane_pos)
            except Exception:
                pass

        if current_time > 20 and (current_time - self.last_ttc_check_time) >= self.ttc_check_period:
            self.last_ttc_check_time = current_time
            risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=self.ttc_threshold)

            if self.accident_edge:
                filtered_pairs = []
                for ego_id, front_id, ttc in risky_pairs:
                    try:
                        if (traci.vehicle.getRoadID(ego_id) == self.accident_edge and
                                self.accident_lane_pos - 400 <= traci.vehicle.getLanePosition(ego_id) <= self.accident_lane_pos + 200):
                            filtered_pairs.append((ego_id, front_id, ttc))
                    except Exception:
                        continue
                risky_pairs = filtered_pairs

            for ego_id, front_id, ttc in risky_pairs:
                if ego_id == self.av0_vehicle:
                    logging.warning("[TTC RISK] t=%.1fs %s -> %s, TTC=%.2fs",
                                    current_time, ego_id, front_id, ttc)

        self.accident_scenario.execute(current_time)

        if self.av0_vehicle and self.current_risk_scenario:
            if isinstance(self.current_risk_scenario, LaneChangeScenario):
                self.current_risk_scenario.execute(
                    current_time,
                    ego_vehicle_id=self.av0_vehicle,
                    accident_vehicles=self.accident_scenario.accident_vehicles
                )
            else:
                self.current_risk_scenario.execute(current_time)

        if self.av0_vehicle and (current_time - self.last_selection_time) >= self.active_duration:
            try:
                traci.vehicle.setSpeedMode(self.av0_vehicle, -1)
                traci.vehicle.setSpeed(self.av0_vehicle, -1)
                traci.vehicle.setLaneChangeMode(self.av0_vehicle, -1)
                traci.vehicle.setColor(self.av0_vehicle, (255, 255, 0))
            except Exception:
                pass
            self.av0_vehicle = None
            self.current_risk_scenario = None

        if (self.accident_scenario.accident_created and
                (current_time - self.last_selection_time) >= self.cycle_period):
            new_av0 = select_av0(self.accident_scenario.accident_vehicles, current_time)
            if new_av0:
                self.av0_vehicle = new_av0
                self.last_selection_time = current_time
                logging.info("选定自车: %s @ t=%.1fs", self.av0_vehicle, current_time)

                try:
                    av0_lane = traci.vehicle.getLaneID(self.av0_vehicle)
                    same_lane_with_accident = False

                    for acc_veh in self.accident_scenario.accident_vehicles:
                        try:
                            if traci.vehicle.getLaneID(acc_veh) == av0_lane:
                                same_lane_with_accident = True
                                break
                        except Exception:
                            continue

                    if same_lane_with_accident:
                        self.current_risk_scenario = FrontVehicleSlowdownScenario(
                            ego_vehicle_id=self.av0_vehicle,
                            start_time=current_time,
                            end_time=current_time + 30
                        )
                        logging.info("自车 %s 与事故车在同一车道 %s，分配前车减速场景",
                                     self.av0_vehicle, av0_lane)
                    else:
                        self.current_risk_scenario = LaneChangeScenario(
                            start_time=current_time,
                            end_time=current_time + 30
                        )
                        logging.info("自车 %s 在车道 %s，与事故车不在同一车道，分配换道场景",
                                     self.av0_vehicle, av0_lane)

                    if self.gui_track:
                        try:
                            traci.gui.trackVehicle("View #0", self.av0_vehicle)
                            traci.gui.setZoom("View #0", 2000.0)
                        except Exception:
                            pass

                except Exception as exc:
                    logging.error("分配场景时出错: %s", exc)
                    self.av0_vehicle = None
                    self.current_risk_scenario = None

        self._handle_collisions()

    def _handle_collisions(self):
        """碰撞车辆原地冻结，并移动到应急车道。"""
        sim_t = traci.simulation.getTime()

        for collision in traci.simulation.getCollisions():
            vids = [
                getattr(collision, "collider", None),
                getattr(collision, "victim", None) or getattr(collision, "collidee", None)
            ]

            for vid in set(v for v in vids if v):
                if vid in traci.vehicle.getIDList():
                    try:
                        if vid not in self.collided:
                            self.collided[vid] = [sim_t, traci.vehicle.getLanePosition(vid), False]

                        t0, pos0, moved = self.collided[vid]

                        traci.vehicle.setSpeedMode(vid, 0)
                        traci.vehicle.setLaneChangeMode(vid, 0)
                        traci.vehicle.setSpeed(vid, 0)

                        if (not moved) and (sim_t - t0 >= 0.1):
                            try:
                                lane_len = traci.lane.getLength("-2_0")
                                pos0 = max(0.0, min(pos0, max(0.0, lane_len - 0.1)))
                            except Exception:
                                pass

                            traci.vehicle.moveTo(vid, "-2_0", pos0)
                            traci.vehicle.changeSublane(vid, -3.5)
                            traci.vehicle.setColor(vid, (255, 255, 255))
                            self.collided[vid][2] = True
                    except Exception:
                        pass

        for vid, (t0, pos0, moved) in list(self.collided.items()):
            if vid not in traci.vehicle.getIDList():
                self.collided.pop(vid, None)
                continue

            if moved:
                continue

            try:
                traci.vehicle.setSpeedMode(vid, 0)
                traci.vehicle.setLaneChangeMode(vid, 0)
                traci.vehicle.setSpeed(vid, 0)

                if sim_t - t0 >= 1.0:
                    try:
                        lane_len = traci.lane.getLength("-2_0")
                        pos0 = max(0.0, min(pos0, max(0.0, lane_len - 0.1)))
                    except Exception:
                        pass

                    traci.vehicle.moveTo(vid, "-2_0", pos0)
                    traci.vehicle.changeSublane(vid, -3.5)
                    traci.vehicle.setColor(vid, (255, 255, 255))
                    self.collided[vid][2] = True
            except Exception:
                pass

    def after_step(self, current_time):
        """在 SUMO 推进一步之后执行后处理。"""
        for vid in traci.vehicle.getIDList():
            self.red_controller.apply(vid, current_time)


# ==================================================================================================
# SUMO -> CARLA only synchronization
# ==================================================================================================
def get_sumo_actor_direct(actor_id):
    """
    不使用 traci.vehicle.subscribe()，直接通过 TraCI 查询 SUMO 车辆状态。
    这样可以避免 Veins/OMNeT++ 收到 unhandled vehicle subscription result。
    """
    try:
        type_id = traci.vehicle.getTypeID(actor_id)

        try:
            vclass = SumoActorClass(traci.vehicle.getVehicleClass(actor_id))
        except Exception:
            vclass = SumoActorClass.PASSENGER

        color = traci.vehicle.getColor(actor_id)

        length = traci.vehicle.getLength(actor_id)
        width = traci.vehicle.getWidth(actor_id)
        height = traci.vehicle.getHeight(actor_id)

        x, y = traci.vehicle.getPosition(actor_id)

        try:
            z = traci.vehicle.getHeight(actor_id) / 2.0
        except Exception:
            z = 0.0

        angle = traci.vehicle.getAngle(actor_id)

        try:
            slope = traci.vehicle.getSlope(actor_id)
        except Exception:
            slope = 0.0

        try:
            signals = traci.vehicle.getSignals(actor_id)
        except Exception:
            signals = 0

        transform = carla.Transform(
            carla.Location(x, y, z),
            carla.Rotation(slope, angle, 0.0)
        )

        extent = carla.Vector3D(
            length / 2.0,
            width / 2.0,
            height / 2.0
        )

        return SumoActor(
            type_id,
            vclass,
            transform,
            signals,
            extent,
            color
        )

    except traci.exceptions.TraCIException:
        return None
    except Exception as exc:
        logging.debug("直接读取 SUMO 车辆 %s 状态失败: %s", actor_id, exc)
        return None

def apply_sumo_color_to_carla_blueprint(carla_blueprint, sumo_color):
    """
    强制把 SUMO 的 RGB 颜色写入 CARLA blueprint。
    SUMO color 通常是 (R, G, B, A)，CARLA 只需要 "R,G,B"。
    """
    if carla_blueprint is None:
        return

    if not carla_blueprint.has_attribute("color"):
        return

    try:
        r, g, b = sumo_color[:3]
        carla_blueprint.set_attribute("color", f"{int(r)},{int(g)},{int(b)}")
    except Exception as exc:
        logging.warning("设置 CARLA blueprint 颜色失败: %s", exc)

def update_carla_spectator_to_sumo_vehicle(synchronization, carla_world, sumo_vehicle_id):
    """
    让 CARLA spectator 跟随 SUMO 中的某辆车。
    sumo_vehicle_id 是 SUMO 车辆 ID，例如 risk_controller.av0_vehicle。
    """
    if not sumo_vehicle_id:
        return

    carla_actor_id = synchronization.sumo2carla_ids.get(sumo_vehicle_id)
    if carla_actor_id is None:
        return

    carla_actor = carla_world.get_actor(carla_actor_id)
    if carla_actor is None:
        return

    transform = carla_actor.get_transform()
    location = transform.location

    spectator = carla_world.get_spectator()

    # 俯视视角，类似 SUMO 地图视角
    spectator_location = carla.Location(
        x=location.x,
        y=location.y,
        z=location.z + 45.0
    )

    spectator_rotation = carla.Rotation(
        pitch=-90.0,
        yaw=transform.rotation.yaw - 90,
        roll=0.0
    )

    spectator.set_transform(
        carla.Transform(spectator_location, spectator_rotation)
    )

class SumoToCarlaOnlySynchronization(SimulationSynchronization):
    """
    无订阅版 SUMO -> CARLA 同步。
    只显示 SUMO 车辆到 CARLA，不做 CARLA -> SUMO。
    不调用 self.sumo.subscribe() / self.sumo.get_actor()。
    """
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sumo2carla_colors = {}

    def tick(self):
        # -----------------
        # SUMO step
        # -----------------
        success = self.sumo.tick()
        if success is False:
            logging.error("sumo.tick() failed.")
            return False

        # 当前 SUMO 中真实存在的车辆
        current_sumo_ids = set(traci.vehicle.getIDList())

        # -----------------
        # 删除已经离开 SUMO 的 CARLA actor
        # -----------------
        for sumo_actor_id in list(self.sumo2carla_ids.keys()):
            if sumo_actor_id not in current_sumo_ids:
                carla_actor_id = self.sumo2carla_ids.pop(sumo_actor_id)
                self.sumo2carla_colors.pop(sumo_actor_id, None)

                try:
                    self.carla.destroy_actor(carla_actor_id)
                except Exception as exc:
                    logging.warning(
                        "销毁离开 SUMO 的 CARLA actor 失败: %s -> %s",
                        sumo_actor_id,
                        exc
                    )

        # -----------------
        # SUMO 新车辆 -> CARLA spawn
        # -----------------
        for sumo_actor_id in current_sumo_ids:
            if sumo_actor_id in self.sumo2carla_ids:
                continue

            sumo_actor = get_sumo_actor_direct(sumo_actor_id)
            if sumo_actor is None:
                continue

            carla_blueprint = BridgeHelper.get_carla_blueprint(
                sumo_actor,
                self.sync_vehicle_color
            )

            if carla_blueprint is None:
                continue

            if self.sync_vehicle_color:
                apply_sumo_color_to_carla_blueprint(carla_blueprint, sumo_actor.color)

            carla_transform = BridgeHelper.get_carla_transform(
                sumo_actor.transform,
                sumo_actor.extent
            )

            # 防止 CARLA 因为贴地/碰撞导致 spawn 失败
            carla_transform.location.z += 14.5

            carla_actor_id = self.carla.spawn_actor(
                carla_blueprint,
                carla_transform
            )

            if carla_actor_id != INVALID_ACTOR_ID:
                self.sumo2carla_ids[sumo_actor_id] = carla_actor_id
                self.sumo2carla_colors[sumo_actor_id] = sumo_actor.color
                logging.debug("SUMO -> CARLA spawn: %s -> %s", sumo_actor_id, carla_actor_id)

        # -----------------
        # 更新 CARLA 中已有车辆的位置
        # -----------------
        for sumo_actor_id, carla_actor_id in list(self.sumo2carla_ids.items()):
            if sumo_actor_id not in current_sumo_ids:
                continue

            sumo_actor = get_sumo_actor_direct(sumo_actor_id)
            if sumo_actor is None:
                continue

            carla_actor = self.carla.get_actor(carla_actor_id)
            if carla_actor is None:
                logging.warning(
                    "CARLA actor 不存在，清理映射并等待下一帧重建: %s",
                    sumo_actor_id
                )
                self.sumo2carla_ids.pop(sumo_actor_id, None)
                self.sumo2carla_colors.pop(sumo_actor_id, None)
                continue

            # 如果 SUMO 颜色变了，则重新生成 CARLA 车辆
            if self.sync_vehicle_color:
                old_color = self.sumo2carla_colors.get(sumo_actor_id)
                new_color = sumo_actor.color

                if old_color != new_color:
                    old_transform = carla_actor.get_transform()

                    # 删除旧 CARLA actor
                    self.carla.destroy_actor(carla_actor_id)

                    # 用 SUMO 新颜色重新创建 blueprint
                    carla_blueprint = BridgeHelper.get_carla_blueprint(
                        sumo_actor,
                        True
                    )

                    if carla_blueprint is None:
                        self.sumo2carla_ids.pop(sumo_actor_id, None)
                        self.sumo2carla_colors.pop(sumo_actor_id, None)
                        continue

                    apply_sumo_color_to_carla_blueprint(carla_blueprint, new_color)

                    carla_transform = BridgeHelper.get_carla_transform(
                        sumo_actor.transform,
                        sumo_actor.extent
                    )
                    carla_transform.location.z += 14.5

                    new_carla_actor_id = self.carla.spawn_actor(
                        carla_blueprint,
                        carla_transform
                    )

                    if new_carla_actor_id != INVALID_ACTOR_ID:
                        self.sumo2carla_ids[sumo_actor_id] = new_carla_actor_id
                        self.sumo2carla_colors[sumo_actor_id] = new_color
                        carla_actor_id = new_carla_actor_id
                        carla_actor = self.carla.get_actor(carla_actor_id)
                        logging.info(
                            "CARLA车辆颜色已同步: %s -> %s",
                            sumo_actor_id,
                            new_color
                        )
                    else:
                        self.sumo2carla_ids.pop(sumo_actor_id, None)
                        self.sumo2carla_colors.pop(sumo_actor_id, None)
                        continue

            carla_transform = BridgeHelper.get_carla_transform(
                sumo_actor.transform,
                sumo_actor.extent
            )

            # 防止 CARLA 因为贴地/碰撞导致 spawn 失败
            carla_transform.location.z += 14.5

            if self.sync_vehicle_lights:
                carla_lights = BridgeHelper.get_carla_lights_state(
                    carla_actor.get_light_state(),
                    sumo_actor.signals
                )
            else:
                carla_lights = None

            self.carla.synchronize_vehicle(
                carla_actor_id,
                carla_transform,
                carla_lights
            )

        # -----------------
        # 交通灯同步，可选
        # -----------------
        if self.tls_manager == 'sumo':
            common_landmarks = self.sumo.traffic_light_ids & self.carla.traffic_light_ids
            for landmark_id in common_landmarks:
                sumo_tl_state = self.sumo.get_traffic_light_state(landmark_id)
                carla_tl_state = BridgeHelper.get_carla_traffic_light_state(sumo_tl_state)
                self.carla.synchronize_traffic_light(landmark_id, carla_tl_state)

        # -----------------
        # CARLA step only，不做 CARLA -> SUMO
        # -----------------
        self.carla.tick()

        return True


# ==================================================================================================
# main loop
# ==================================================================================================

def run(args):
    sumo_simulation = SumoSimulation(
        args.sumo_cfg_file,
        args.step_length,
        args.sumo_host,
        args.sumo_port,
        args.sumo_gui,
        args.client_order
    )

    carla_simulation = CarlaSimulation(
        args.carla_host,
        args.carla_port,
        args.step_length
    )

    synchronization_cls = SimulationSynchronization if args.bidirectional else SumoToCarlaOnlySynchronization
    synchronization = synchronization_cls(
        sumo_simulation,
        carla_simulation,
        args.tls_manager,
        args.sync_vehicle_color,
        args.sync_vehicle_lights
    )

    risk_controller = RiskController(
        accident_start=args.accident_start,
        accident_end=args.accident_end,
        cycle_period=args.cycle_period,
        active_duration=args.active_duration,
        ttc_check_period=args.ttc_check_period,
        ttc_threshold=args.ttc_threshold,
        gui_track=(not args.no_gui_track)
    )

    try:
        logging.info("开始 SUMO + 风险逻辑 + CARLA 联合仿真")
        while traci.simulation.getTime() < args.risk_end_time:
            start_wall = time.time()

            current_time = traci.simulation.getTime()
            risk_controller.before_step(current_time)

            synchronization.tick()
            # vehicles = carla_simulation.world.get_actors().filter("vehicle.*")
            # print(f"[CARLA] 当前车辆数量: {len(vehicles)}")
            # if len(vehicles) > 0:
            #     v = vehicles[0]
            #     transform = v.get_transform()
            #     loc = transform.location
            #     yaw = transform.rotation.yaw
            #
            #     # 先用俯视镜头，最容易确认车辆位置
            #     carla_simulation.world.get_spectator().set_transform(
            #         carla.Transform(
            #             carla.Location(
            #                 x=loc.x,
            #                 y=loc.y,
            #                 z=loc.z + 35.0
            #             ),
            #             carla.Rotation(
            #                 pitch=-90.0,
            #                 yaw=yaw,
            #                 roll=0.0
            #             )
            #         )
            #     )
            #
            # for i, v in enumerate(vehicles):
            #     if i >= 3:
            #         break
            #     print(f"[CARLA] actor={v.id}, type={v.type_id}, loc={v.get_location()}")

            # 让 CARLA 镜头跟随 SUMO 中选中的自车
            update_carla_spectator_to_sumo_vehicle(
                synchronization,
                carla_simulation.world,
                risk_controller.av0_vehicle
            )

            current_time = traci.simulation.getTime()
            risk_controller.after_step(current_time)

            elapsed = time.time() - start_wall
            if elapsed < args.step_length:
                time.sleep(args.step_length - elapsed)

        logging.info("仿真正常完成")

    except KeyboardInterrupt:
        logging.info("用户中断仿真")

    except Exception as exc:
        logging.exception("联合仿真出现错误: %s", exc)

    finally:
        logging.info("清理 SUMO-CARLA 同步资源")
        try:
            synchronization.close()
        except Exception as exc:
            logging.warning("关闭同步器时出错: %s", exc)


def main():
    argparser = argparse.ArgumentParser(description=__doc__)

    argparser.add_argument(
        'sumo_cfg_file',
        nargs='?',
        default=r'inputs/scene5/simulation_carla.sumo.cfg',
        help='SUMO configuration file'
    )

    argparser.add_argument('--carla-host', default='127.0.0.1', help='CARLA host')
    argparser.add_argument('--carla-port', default=2000, type=int, help='CARLA port')
    argparser.add_argument('--sumo-host', default=None, help='SUMO host. Connect existing SUMO if set.')
    argparser.add_argument('--sumo-port', default=None, type=int, help='SUMO TraCI port. Use launchd "Starting SUMO ... on port XXXXX".')
    argparser.add_argument('--sumo-gui', action='store_true', help='Run SUMO GUI if this script starts SUMO')
    argparser.add_argument('--step-length', default=0.01, type=float, help='Simulation step length')
    argparser.add_argument('--client-order', default=2, type=int, help='TraCI client order for this script')

    argparser.add_argument('--sync-vehicle-lights', action='store_true')
    argparser.add_argument('--sync-vehicle-color', action='store_true')
    argparser.add_argument('--sync-vehicle-all', action='store_true')
    argparser.add_argument('--tls-manager', choices=['none', 'sumo', 'carla'], default='none')
    argparser.add_argument('--bidirectional', action='store_true',
                           help='Use original official bidirectional SUMO<->CARLA sync. Default is SUMO->CARLA only.')

    argparser.add_argument('--risk-end-time', default=180.0, type=float)
    argparser.add_argument('--accident-start', default=10.0, type=float)
    argparser.add_argument('--accident-end', default=180.0, type=float)
    argparser.add_argument('--cycle-period', default=10.0, type=float)
    argparser.add_argument('--active-duration', default=7.0, type=float)
    argparser.add_argument('--ttc-check-period', default=1.0, type=float)
    argparser.add_argument('--ttc-threshold', default=2.5, type=float)
    argparser.add_argument('--no-gui-track', action='store_true')
    argparser.add_argument('--debug', action='store_true')

    args = argparser.parse_args()

    if args.sync_vehicle_all:
        args.sync_vehicle_lights = True
        args.sync_vehicle_color = True

    if args.debug:
        logging.basicConfig(format='%(asctime)s [%(levelname)s] %(message)s',
                            level=logging.DEBUG,
                            datefmt='%H:%M:%S')
    else:
        logging.basicConfig(format='%(asctime)s [%(levelname)s] %(message)s',
                            level=logging.INFO,
                            datefmt='%H:%M:%S')

    run(args)


if __name__ == '__main__':
    main()
