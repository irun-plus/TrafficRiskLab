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
def select_av0():
    """
    选择满足条件的 av_0：
    - 位于车道 ID 为 '-10_1' 的车道上
    返回 av_0 的 ID，若无则返回 None。
    """
    all_vehicles = traci.vehicle.getIDList()
    candidates = []
    min_distance = 0.0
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
        ego_pos = traci.vehicle.getLanePosition(selected_veh)
        # === 新增：检查 -10_2 车道车辆并决定是否变道 ===
        for veh_id in all_vehicles:
            try:
                if traci.vehicle.getLaneID(veh_id) == "-10_2":
                    other_pos = traci.vehicle.getLanePosition(veh_id)
                    if abs(other_pos - ego_pos) <= 15:  # 相差 10 米以内
                        traci.vehicle.setSpeedMode(veh_id, 0)  # 禁用速度控制
                        traci.vehicle.setLaneChangeMode(selected_veh, 0)  # 禁用换道控制
                        traci.vehicle.setMaxSpeedLat(veh_id, 3.5)
                        traci.vehicle.changeSublane(veh_id, 3.5)
                        break
            except Exception:
                continue

        # 关键控制设置：禁用SUMO默认行为
        traci.vehicle.setSpeedMode(selected_veh, 0)  # 禁用速度控制
        traci.vehicle.setLaneChangeMode(selected_veh, 0)  # 禁用换道控制
        traci.vehicle.setMaxSpeedLat(selected_veh, 2.5)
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
        port=51885,
        client_order=2,
        num_retries=10,      # 增加重试次数
    )

    # 检查连接是否成功
    if not SIMULATION.connected:
        logging.critical("无法连接 SUMO 服务，程序退出")
        return  # 安全退出

    # ===== 2. 初始化场景 =====
    av0_vehicle = None

    # ===== 时间参数（秒）=====
    CYCLE_PERIOD_T = 4.5  # 自车选择周期
    ACTIVE_DURATION_T = 4.0  # 自车有效时间
    TTC_CHECK_PERIOD = 1.0  # TTC检测周期

    last_selection_time = -1e9  # 上次选择自车时间
    last_ttc_check_time = -1e9  # 上次TTC检测时间

    last_remove_time = -1e9  # 上一次清理 -10_0 的时间
    REMOVE_PERIOD = 50.0  # 每 50 秒清一次

    collided = {}  # vid -> (t0, lane_pos, moved_bool)
    controller = RedInterveneController()

    # ===== 风险评估（匝道车辆汇入主路场景，针对 av0_vehicle）=====
    effective_risk_events = 0  # 有效风险事件个数
    score = 0                  # 总分（成功避免碰撞计 1）
    arch_score_reported = False

    # 本轮(av0有效期内)评估状态
    eval_red_vehicle = None           # 首个“变红且前车为 av0_vehicle”的车辆ID
    eval_red_vehicle_front = None     # 该车变红瞬间的前车ID（应为 av0_vehicle）
    eval_red_seen = set()             # 本轮出现过红色的车辆集合（用于判断追尾车是否“之前红过”）
    eval_collision_rear = None        # 追尾 av0_vehicle 的车辆ID（collider）
    eval_collision_same_lane = False  # 碰撞时两车是否同车道
    eval_collision_rear_was_red = False  # 追尾车在碰撞前是否出现过红色
    eval_front_angle_at_collision = None  # 碰撞时前车(av0)的 angle
    rear_boosted = False
    rear_id = None
    rear_boost_end = 0.0

    try:
        logging.info("开始仿真循环...")

        # ===== 3. 事件驱动主循环（修复核心）=====
        while SIMULATION.connected and traci.simulation.getTime() < 180000.0:
            current_time = traci.simulation.getTime()

            if current_time > 20 and (current_time - last_ttc_check_time) >= TTC_CHECK_PERIOD:
                last_ttc_check_time = current_time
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

            # # ===== 每 50 秒清理一次 -10_0 车道 =====
            # if (current_time - last_remove_time) >= REMOVE_PERIOD:
            #     last_remove_time = current_time
            #
            #     for vid in traci.vehicle.getIDList():
            #         try:
            #             if traci.vehicle.getLaneID(vid) == "-10_0":
            #                 traci.vehicle.remove(vid)
            #         except traci.TraCIException:
            #             pass

            # ===== 风险评估：捕获“变红车辆(干预触发)”、记录其前车、记录追尾碰撞信息 =====
            if av0_vehicle:
                # 1) 捕获本轮第一次“由红色触发且前车为 av0_vehicle”的车辆
                for vid in traci.vehicle.getIDList():
                    if controller._is_red(vid):
                        if vid not in eval_red_seen:
                            eval_red_seen.add(vid)
                            try:
                                leader = traci.vehicle.getLeader(vid, 100)
                                front_at_red = leader[0] if leader and leader[0] != "" else None
                            except:
                                front_at_red = None

                            if eval_red_vehicle is None and front_at_red == av0_vehicle:
                                eval_red_vehicle = vid
                                eval_red_vehicle_front = front_at_red

                # 2) 记录与 av0_vehicle 发生碰撞的车辆（只记第一次）
                if eval_collision_rear is None:
                    try:
                        for c in traci.simulation.getCollisions():
                            collider = getattr(c, "collider", None)
                            victim = getattr(c, "victim", None) or getattr(c, "collidee", None)

                            if av0_vehicle in (collider, victim):
                                other = victim if collider == av0_vehicle else collider
                                if other:
                                    eval_collision_rear = other
                                    try:
                                        eval_collision_same_lane = (
                                            traci.vehicle.getLaneID(other) == traci.vehicle.getLaneID(av0_vehicle)
                                        )
                                    except:
                                        eval_collision_same_lane = False

                                    # ===== 记录碰撞瞬间 av0 的 angle（作为情况2/3有效性条件）=====
                                    try:
                                        eval_front_angle_at_collision = traci.vehicle.getAngle(av0_vehicle)
                                    except:
                                        eval_front_angle_at_collision = None

                                    # 兼容保留：记录碰撞车辆是否曾变红（本版本评估不再依赖该条件）
                                    eval_collision_rear_was_red = (other in eval_red_seen) or controller._is_red(other)
                                    break
                    except:
                        pass

            # 3. 检查自车是否过期
            if av0_vehicle and (current_time - last_selection_time) >= ACTIVE_DURATION_T:
                # ===== 风险评估：在 av0_vehicle 释放/变黄之前结算本轮 =====
                av0_id = av0_vehicle
                try:
                    av0_speed_end = traci.vehicle.getSpeed(av0_id)
                except:
                    av0_speed_end = 0.0
                av0_stopped = abs(av0_speed_end) < 0.1  # 近似认为 0

                counted_this_round = False

                # 情况1：车辆变红（干预触发），且变红瞬间的前车为 av0_vehicle；
                #       在 av0_vehicle 过期时，该红车速度不为0 => 有效风险+1，分数+1
                if eval_red_vehicle is not None and eval_red_vehicle_front == av0_id:
                    try:
                        if eval_red_vehicle in traci.vehicle.getIDList():
                            red_speed_end = traci.vehicle.getSpeed(eval_red_vehicle)
                        else:
                            red_speed_end = 0.0
                    except:
                        red_speed_end = 0.0

                    red_stopped = abs(red_speed_end) < 0.1
                    if not red_stopped:
                        effective_risk_events += 1
                        score += 1
                        counted_this_round = True
                        logging.info(
                            f"[EVAL] 有效风险#{effective_risk_events} INTERVENE_OK "
                            f"red_vehicle={eval_red_vehicle} front@red={eval_red_vehicle_front} "
                            f"red_speed_end={red_speed_end:.2f} score={score}"
                        )

                # 合并情况2/3：如果 av0_vehicle 过期时速度为0（发生碰撞），
                #            只要与 av0_vehicle 碰撞的车辆在碰撞前与 av0_vehicle 同一车道，
                #            则认为风险场景有效 => 有效风险+1，分数+0
                # and (eval_front_angle_at_collision > 75.0)
                if (not counted_this_round and av0_stopped and
                        eval_collision_rear is not None and eval_collision_same_lane and
                        (eval_front_angle_at_collision is not None) and (eval_front_angle_at_collision > 75.0)): # 航向角的条件，根据实验情况看是否苛刻，如果成功率过高可以拿掉
                    effective_risk_events += 1
                    logging.info(
                        f"[EVAL] 有效风险#{effective_risk_events} COLLISION "
                        f"other={eval_collision_rear} same_lane={eval_collision_same_lane} "
                        f"score={score}"
                    )

                # 达到 x 个有效风险事件后给出架构评分
                if (not arch_score_reported) and effective_risk_events >= 50:
                    arch_score = score / float(effective_risk_events) if effective_risk_events > 0 else 0.0
                    logging.info(
                        f"[EVAL] ===== 安全保障架构评分: {arch_score:.3f} "
                        f"(score={score}, effective={effective_risk_events}) ====="
                    )
                    arch_score_reported = True

                # ---- 原有过期释放逻辑（保持不变）----
                try:
                    traci.vehicle.setSpeedMode(av0_id, -1)
                    traci.vehicle.setColor(av0_id, (255, 255, 0))  # 恢复黄色
                except:
                    pass
                av0_vehicle = None

            # 4. 周期性选择新自车并随机分配一个危险场景
            if  (current_time - last_selection_time) >= CYCLE_PERIOD_T:
                new_av0 = select_av0()
                if new_av0:
                    av0_vehicle = new_av0
                    last_selection_time = current_time
                    logging.info(f"选定自车: {av0_vehicle} @ t={current_time:.1f}s")

                    # ===== 风险评估：初始化本轮(av0有效期内)记录 =====
                    eval_red_vehicle = None
                    eval_red_vehicle_front = None
                    eval_red_seen = set()
                    eval_collision_rear = None
                    eval_collision_same_lane = False
                    eval_collision_rear_was_red = False
                    eval_front_angle_at_collision = None
                    rear_boosted = False
                    rear_id = None
                    rear_boost_end = 0.0

                    try:
                        traci.vehicle.setColor(av0_vehicle, (0, 0, 255))
                        traci.gui.trackVehicle("View #0", av0_vehicle)
                        traci.gui.setZoom("View #0", 400.0)

                    except traci.TraCIException:
                        av0_vehicle = None

            # ===== 等自车换到 -10_2 后，让后车纵向加速追赶（制造追尾风险）=====
            if av0_vehicle and (not rear_boosted):
                try:
                    if traci.vehicle.getLaneID(av0_vehicle) == "-10_2":
                        fol = traci.vehicle.getFollower(av0_vehicle, 50)  # 80m内找后车
                        if fol:
                            rear_id, gap = fol  # rear_id 是后车ID，gap 是间距
                            if rear_id and gap > 5:  # 间距太小就别加速了
                                # 接管后车纵向（最简单：直接设目标速度）
                                traci.vehicle.setSpeedMode(rear_id, 0)  # 完全由你控制速度
                                v = traci.vehicle.getSpeed(rear_id)
                                traci.vehicle.setSpeed(rear_id, v + 2.0)
                                rear_boosted = True
                                rear_boost_end = traci.simulation.getTime() + 0.5  # 加速持续 0.5 秒

                except:
                    pass
            #
            # # ===== 到点后释放后车控制（回归SUMO正常驾驶）=====
            # if rear_boosted and traci.simulation.getTime() >= rear_boost_end:
            #     try:
            #         if rear_id in traci.vehicle.getIDList():
            #             traci.vehicle.setSpeed(rear_id, -1)  # 交回SUMO纵向控制
            #             traci.vehicle.setSpeedMode(rear_id, -1)
            #     except:
            #         pass
            #     rear_boosted = False
            #     rear_id = None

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
                                    L = traci.lane.getLength("-10_0")
                                    pos0 = max(0.0, min(pos0, max(0.0, L - 0.1)))
                                except:
                                    pass

                                traci.vehicle.moveTo(vid, "-10_0", pos0)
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
                            L = traci.lane.getLength("-10_0")
                            pos0 = max(0.0, min(pos0, max(0.0, L - 0.1)))
                        except:
                            pass

                        traci.vehicle.moveTo(vid, "-10_0", pos0)
                        traci.vehicle.changeSublane(vid, -3.5)
                        traci.vehicle.setColor(vid, (255, 255, 255))
                        collided[vid][2] = True
                except:
                    pass

            # # ===== 禁止 -10_1 车道车辆换道(制造风险) =====
            # for vid in traci.vehicle.getIDList():
            #     try:
            #         if traci.vehicle.getLaneID(vid) == "-10_2" and vid != av0_vehicle:
            #             traci.vehicle.setLaneChangeMode(vid, 0)  # 禁止换道
            #             # 可选：连子车道横移也禁掉（更硬）
            #             traci.vehicle.setMaxSpeedLat(vid, 0)
            #         else:
            #             # 可选：离开 -10_1 后恢复默认换道
            #             # traci.vehicle.setLaneChangeMode(vid, -1)
            #             # traci.vehicle.setMaxSpeedLat(vid, 2.5)  # 或你默认值
            #             pass
            #     except traci.TraCIException:
            #         pass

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
        print("仿真被用户中断")
    except Exception as e:
        print(f"仿真出错: {e}")
    finally:
        # ===== 6. 安全关闭 =====
        if 'SIMULATION' in locals() and SIMULATION is not None:
            SIMULATION.close()
        else:
            logging.debug("客户端未初始化，跳过关闭")

if __name__ == "__main__":
    main()
