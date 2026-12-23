#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
risk2_sumo_carla.py

将 risk2.py 改造成 SUMO + CARLA 联合仿真脚本。

使用方式：
1. OMNeT++/Veins 启动 SUMO，作为 TraCI client 1。
2. 本脚本连接同一个 SUMO TraCI 端口，作为 TraCI client 2。
3. 本脚本内部执行 risk2 风险逻辑，并把 SUMO 车辆同步显示到 CARLA。

# 启动方式 python risk_sumo_carla.py inputs/scene8/simulation.sumo.cfg --sumo-host 127.0.0.1 --sumo-port 54317 --client-order 2 --step-length 0.05 --tls-manager none --sync-vehicle-color
查看carla端口： netstat -ano | findstr :2000
关闭多余端口： taskkill /PID 9888 /F

注意：
- 如果由 OMNeT++/sumo-launchd 启动 SUMO，--sumo-port 要填写 launchd 输出中的
  "Starting SUMO ... on port XXXXX" 的 XXXXX。
- 使用本脚本后，不要再单独运行原 risk2.py。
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
from sumo_integration.sumo_simulation import SumoSimulation, SumoActor, SumoActorClass  # pylint: disable=wrong-import-position
from run_synchronization import SimulationSynchronization  # pylint: disable=wrong-import-position


# ==================================================================================================
# risk2 helpers
# ==================================================================================================

def select_av0(target_lane="-10_1", min_distance=0.0, max_distance=50.0):
    """
    选择满足条件的 av_0：
    - 位于车道 ID 为 '-10_1' 的车道上
    返回 av_0 的 ID，若无则返回 None。
    """
    all_vehicles = traci.vehicle.getIDList()
    candidates = []

    for veh_id in all_vehicles:
        try:

            # 获取车辆所在车道ID
            lane_id = traci.vehicle.getLaneID(veh_id)

            # 检查车道ID是否以"-10_1"开头
            if lane_id != target_lane:  # 严格等于目标车道
                continue

            # 获取车辆行驶总距离
            road_distance = traci.vehicle.getLanePosition(veh_id)

            # 检查行驶距离
            if not (min_distance <= road_distance <= max_distance):
                continue

            candidates.append(veh_id)

        except traci.TraCIException:
            continue  # 忽略已离开路网的车辆
        except Exception as exc:
            print(f"处理车辆 {veh_id} 时出错: {str(exc)}")

    # 随机选择并配置自车
    if candidates:
        selected_veh = random.choice(candidates)

        # 视觉标记（蓝色）
        traci.vehicle.setColor(selected_veh, (0, 0, 255))

        # 关键控制设置：禁用SUMO默认行为
        traci.vehicle.setSpeedMode(selected_veh, 0)  # 禁用速度控制
        traci.vehicle.setLaneChangeMode(selected_veh, 0)  # 禁用换道控制
        traci.vehicle.setMaxSpeedLat(selected_veh, 3.5)
        traci.vehicle.changeSublane(selected_veh, 3.5)
        traci.vehicle.setAcceleration(selected_veh, -2, 2)
        print(f"选定自车 av_0: {selected_veh} | 车道: {traci.vehicle.getLaneID(selected_veh)}")
        return selected_veh

    # print(f"警告：在 -10_1 未找到符合条件的车辆 (共{len(all_vehicles)}辆车)")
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


# ==================================================================================================
# -- 风险干预(风险研判已在omnet++中实现) -------------------------------------------------------------------------------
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
                traci.vehicle.setSpeedMode(vid, -1)
                traci.vehicle.setLaneChangeMode(vid, -1)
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
                traci.vehicle.setSpeedMode(vid, -1)
                traci.vehicle.setLaneChangeMode(vid, -1)

                # 2) 微调安全模型
                traci.vehicle.setTau(vid, 0.3)
                traci.vehicle.setMinGap(vid, 2.5)
                traci.vehicle.setDecel(vid, 4.5)

                # 安排 3 秒后释放
                self.release_at[vid] = current_time + self.release_after
            except traci.TraCIException:
                pass


class RiskController:
    """
    原 risk2.py 主循环中的风险状态机。
    注意：这里不再连接 SUMO，也不再调用 traci.simulationStep()。
    SUMO 推进由 SimulationSynchronization.tick() 统一完成。
    """

    def __init__(self,
                 cycle_period=4.5,
                 active_duration=4.0,
                 ttc_check_period=1.0,
                 ttc_threshold=2.5,
                 select_lane="-10_1",
                 select_min_position=0.0,
                 select_max_position=50.0,
                 risk_lane="-10_2",
                 risk_min_position=0.0,
                 risk_max_position=150.0,
                 gui_track=True):
        self.av0_vehicle = None

        self.cycle_period = cycle_period
        self.active_duration = active_duration
        self.ttc_check_period = ttc_check_period
        self.ttc_threshold = ttc_threshold
        self.select_lane = select_lane
        self.select_min_position = select_min_position
        self.select_max_position = select_max_position
        self.risk_lane = risk_lane
        self.risk_min_position = risk_min_position
        self.risk_max_position = risk_max_position
        self.gui_track = gui_track

        self.last_selection_time = -1e9
        self.last_ttc_check_time = -1e9

        self.red_controller = RedInterveneController()

    def before_step(self, current_time):
        """在 SUMO 推进一步之前执行 risk2 的风险控制逻辑。"""
        if current_time > 20 and (current_time - self.last_ttc_check_time) >= self.ttc_check_period:
            self.last_ttc_check_time = current_time
            risky_pairs = detect_ttc_risk_vehicles_simple(ttc_threshold=self.ttc_threshold)

            # =====【每一步进行TTC风险研判】=====
            TARGET_LANE = self.risk_lane
            MIN_POSITION = self.risk_min_position
            MAX_POSITION = self.risk_max_position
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
                except Exception as exc:
                    print(f"过滤风险车辆时出错 ({ego_id}): {str(exc)}")

            risky_pairs = filtered_pairs  # 应用新过滤条件

            # 打印风险车辆（每秒一次）
            for ego_id, front_id, ttc in risky_pairs:
                if front_id == self.av0_vehicle:
                    print(f"[TTC RISK] t={current_time:.1f}s {ego_id} -> {front_id}, TTC={ttc:.2f}s")

        # 3. 检查自车是否过期
        if self.av0_vehicle and (current_time - self.last_selection_time) >= self.active_duration:
            try:
                traci.vehicle.setSpeedMode(self.av0_vehicle, -1)
                traci.vehicle.setColor(self.av0_vehicle, (255, 255, 0))  # 恢复黄色
            except Exception:
                pass
            self.av0_vehicle = None

        # 4. 周期性选择新自车并随机分配一个危险场景
        if (current_time - self.last_selection_time) >= self.cycle_period:
            new_av0 = select_av0(
                target_lane=self.select_lane,
                min_distance=self.select_min_position,
                max_distance=self.select_max_position
            )
            if new_av0:
                self.av0_vehicle = new_av0
                self.last_selection_time = current_time
                logging.info("选定自车: %s @ t=%.1fs", self.av0_vehicle, current_time)
                try:
                    traci.vehicle.setColor(self.av0_vehicle, (0, 0, 255))
                    if self.gui_track:
                        traci.gui.trackVehicle("View #0", self.av0_vehicle)
                        traci.gui.setZoom("View #0", 400.0)

                except traci.TraCIException:
                    self.av0_vehicle = None

        # ===== 禁止 -10_1 车道车辆换道(制造风险) =====
        for vid in traci.vehicle.getIDList():
            try:
                if traci.vehicle.getLaneID(vid) == "-10_2" and vid != self.av0_vehicle:
                    traci.vehicle.setLaneChangeMode(vid, 0)
                    traci.vehicle.setMaxSpeedLat(vid, 0)
                else:
                    pass
            except traci.TraCIException:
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
            carla_transform.location.z += 13.5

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
                    # 删除旧 CARLA actor
                    self.carla.destroy_actor(carla_actor_id)

                    # 用 SUMO 新颜色重新创建 blueprint
                    carla_blueprint = BridgeHelper.get_carla_blueprint(
                        sumo_actor,
                        True
                    )

                    if carla_blueprint is not None and carla_blueprint.has_attribute("color"):
                        r, g, b = new_color[:3]
                        carla_blueprint.set_attribute("color", f"{r},{g},{b}")

                    if carla_blueprint is None:
                        self.sumo2carla_ids.pop(sumo_actor_id, None)
                        self.sumo2carla_colors.pop(sumo_actor_id, None)
                        continue

                    carla_transform = BridgeHelper.get_carla_transform(
                        sumo_actor.transform,
                        sumo_actor.extent
                    )
                    carla_transform.location.z += 13.5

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
            carla_transform.location.z += 13.5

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
        cycle_period=args.cycle_period,
        active_duration=args.active_duration,
        ttc_check_period=args.ttc_check_period,
        ttc_threshold=args.ttc_threshold,
        select_lane=args.select_lane,
        select_min_position=args.select_min_position,
        select_max_position=args.select_max_position,
        risk_lane=args.risk_lane,
        risk_min_position=args.risk_min_position,
        risk_max_position=args.risk_max_position,
        gui_track=(not args.no_gui_track)
    )

    try:
        logging.info("开始 SUMO + risk2 风险逻辑 + CARLA 联合仿真")
        while traci.simulation.getTime() < args.risk_end_time:
            start_wall = time.time()

            current_time = traci.simulation.getTime()
            risk_controller.before_step(current_time)

            synchronization.tick()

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
    argparser.add_argument('--cycle-period', default=4.5, type=float)
    argparser.add_argument('--active-duration', default=4.0, type=float)
    argparser.add_argument('--ttc-check-period', default=1.0, type=float)
    argparser.add_argument('--ttc-threshold', default=2.5, type=float)
    argparser.add_argument('--select-lane', default='-10_1')
    argparser.add_argument('--select-min-position', default=0.0, type=float)
    argparser.add_argument('--select-max-position', default=50.0, type=float)
    argparser.add_argument('--risk-lane', default='-10_2')
    argparser.add_argument('--risk-min-position', default=0.0, type=float)
    argparser.add_argument('--risk-max-position', default=150.0, type=float)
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
