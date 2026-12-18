from dataclasses import dataclass
from typing import Optional, Tuple
import math
import threading

import matplotlib
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from rm_interfaces.msg import GimbalCmd
from referee_msg.msg import Referee
from nav_msgs.msg import Path
from std_msgs.msg import Int8

from Sentry_state.sentry_mpc import (
    MPCConfig,
    POSTURE_ATTACK,
    POSTURE_DEFENSE,
    POSTURE_MOVE,
    POSTURE_ATTACK_PRO,
    POSTURE_DEFENSE_PRO,
    POSTURE_MOVE_PRO,
    POSTURE_PRO_TO_BASE,
    SentryMPC,
    SentryObservation,
    SentryState,
)
from Sentry_state.visualization_panel import SentryStatePanel


# Referee fields we actually unpack.
REQUIRED_REFEREE_FIELDS: Tuple[str, ...] = (
    "remain_HP",
    "max_HP",
    "bullet_cooling_speed",
    "shooter_heat_limit",
    "shooter_heat_now",
    "remain_energy",
    "stage_remain_time",
)

# Still needed from non-Referee sources.
MISSING_FOR_FULL_MPC: Tuple[str, ...] = (
    "posture",
    "time_in_posture",
    "switch_cd",
    "enemy_visible",
    "enemy_distance",
    "is_aim_locked",
    "target_distance",
    "force_posture(optional)",
)

# 姿态可视化开关：True 开启，False 关闭
SHOW_POSTURE_UI = False

class RefereeMPCNode(Node):
    def __init__(self, show_posture_ui: bool = False) -> None:
        super().__init__("Sentry_MPC")

        self.mpc = SentryMPC()
        self.target_distance: float = 0.0
        self.last_plan_time: Optional[float] = None
        self.plan_timeout: float = 2.0
        # -----------------------------
        # external observations
        # -----------------------------
        self.is_aim_locked: bool = False
        self.enemy_distance: float = 0.0
        self.target_distance: float = 0.0
        self.force_posture: int = 0  # 从外部话题接收的强制姿态控制值

        # -----------------------------
        # posture state machine
        # -----------------------------
        # 服务器已确认反馈的姿态
        self.confirmed_posture: Optional[int] = None

        # 已经请求，但还没确认的目标姿态
        self.pending_posture: Optional[int] = None

        # pending 是从哪个 confirmed_posture 发起的
        self.pending_from: Optional[int] = None

        # 请求发出的时刻
        self.pending_since: Optional[float] = None

        # 当前姿态进入时间（对 confirmed_posture 生效）
        self.posture_enter_time: Optional[float] = None

        # 最近一次发送切换请求的时刻（用于 switch_cd）
        self.last_switch_time: Optional[float] = None

        # 当前统计值
        self.time_in_posture: float = 0.0
        self.switch_cd: float = 0.0

        # 一局内各姿态累计时长（3 个基础姿态 + 3 个强化姿态）
        # 强化姿态的时长同时计入对应基础姿态（15s 包含在 180s 内）
        self.posture_total_time = self._new_posture_total_time()

        # 上一次 referee 回调时刻（仅在 game_progress==4 期间用于累计）
        self.last_tick_time: Optional[float] = None

        # 上一帧 game_progress，用于检测比赛开始上升沿
        self.prev_game_progress: int = 0

        # 等待服务器确认超时时间，可按实际链路调整
        self.pending_timeout: float = 1.5

        # 避免重复连续发布同样的命令
        self.last_publish_action: Optional[int] = None
        self.latest_game_progress: int = 0
        self.latest_referee_state: int = 0
        self.latest_best_action: int = 0

        self.show_posture_ui = bool(show_posture_ui)
        self.panel: Optional[SentryStatePanel] = None
        if self.show_posture_ui:
            self.panel = SentryStatePanel(history_sec=60.0)

        # -----------------------------
        # ROS interfaces
        # -----------------------------
        self.referee_subscription = self.create_subscription(
            Referee,
            "/Referee",
            self.referee_callback,
            10,
        )

        self.gimbal_subscription = self.create_subscription(
            GimbalCmd,
            "/serial/process_gimbal",
            self.auto_aim,
            rclpy.qos.qos_profile_sensor_data,
        )

        self.plan_subscription = self.create_subscription(
            Path,
            "/plan",
            self.plan_callback,
            10,
        )

        # 订阅外部强制姿态控制话题
        self.force_posture_subscription = self.create_subscription(
            Int8,
            "/force_posture",
            self.force_posture_callback,
            10,
        )

        self.state_publisher = self.create_publisher(
            Int8,
            "/serial/request_state_change",
            10,
        )

    # =========================================================
    # helpers
    # =========================================================
    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _new_posture_total_time() -> dict:
        return {
            POSTURE_ATTACK: 0.0,
            POSTURE_DEFENSE: 0.0,
            POSTURE_MOVE: 0.0,
            POSTURE_ATTACK_PRO: 0.0,
            POSTURE_DEFENSE_PRO: 0.0,
            POSTURE_MOVE_PRO: 0.0,
        }

    def reset_match_timers(self, now: float) -> None:
        """
        game_progress 上升到 4（比赛开始）时调用：
        清零一局内所有姿态计时，避免程序启动到比赛开始之间的计时污染。
        """
        self.posture_enter_time = now
        self.time_in_posture = 0.0
        self.last_switch_time = None
        self.switch_cd = 0.0
        self.clear_pending()
        self.posture_total_time = self._new_posture_total_time()
        self.last_tick_time = now

        self.get_logger().info("[match start] reset all posture timers")

    def accumulate_posture_time(self, now: float, game_progress: int) -> None:
        """
        统计一局内各姿态的累计时长。
        仅在 game_progress==4 期间累计；离开 4 后冻结，
        下一次上升到 4 时由 reset_match_timers 清零重新累积。
        """
        if game_progress == 4:
            if self.last_tick_time is not None:
                dt = now - self.last_tick_time
                # 防止消息丢失/卡顿导致的异常大 dt
                if 0.0 < dt <= 1.0:
                    posture = self.confirmed_posture
                    if posture in self.posture_total_time:
                        self.posture_total_time[posture] += dt
                        # 强化姿态的时间同时计入对应基础姿态
                        base = POSTURE_PRO_TO_BASE.get(posture)
                        if base is not None:
                            self.posture_total_time[base] += dt
            self.last_tick_time = now
        else:
            self.last_tick_time = None

    def get_effective_posture(self) -> int:
        """
        给 MPC 用的 posture。
        pending 期间返回 pending_posture，避免 MPC 继续按旧状态重复切换。
        """
        if self.pending_posture is not None:
            return self.pending_posture
        if self.confirmed_posture is not None:
            return self.confirmed_posture
        return 0

    def is_transitioning(self) -> bool:
        return self.pending_posture is not None

    def clear_pending(self) -> None:
        self.pending_posture = None
        self.pending_from = None
        self.pending_since = None

    def update_switch_cd(self, now: float) -> None:
        """
        切换冷却从“发出请求时”开始计时，而不是从服务器反馈到达时开始。
        """
        if self.last_switch_time is None:
            self.switch_cd = 0.0
        else:
            self.switch_cd = max(5.0 - (now - self.last_switch_time),0.0)

    def request_posture_change(self, new_posture: int) -> None:
        """
        发送姿态切换请求。
        规则：
        1. 如果 confirmed 已经是目标，不发
        2. 如果同一个 pending 已存在，不重复发
        3. 如果正在等待另一个 pending，不发新的，防止“第二次切换”
        """
        now = self.now_sec()

        # confirmed 已经是目标姿态，不需要发
        if self.confirmed_posture == new_posture:
            return

        # 已经在等待这个姿态确认，不重复发
        if self.pending_posture == new_posture:
            return

        # 有别的 pending 正在等待，先锁住，不允许新切换
        if self.pending_posture is not None:
            return

        self.pending_posture = new_posture
        self.pending_from = self.confirmed_posture
        self.pending_since = now
        self.last_switch_time = now

        act = Int8()
        act.data = int(new_posture)
        self.state_publisher.publish(act)

        self.last_publish_action = int(new_posture)

        self.get_logger().info(
            f"[request] confirmed={self.confirmed_posture}, "
            f"pending_from={self.pending_from}, pending_to={self.pending_posture}"
        )

    def update_posture_timers(self, feedback_posture: int) -> None:
        """
        根据服务器反馈更新姿态与计时。
        关键规则：
        1. pending 存在时，反馈变成 pending_posture -> 视为对上一次请求的确认
        2. pending 超时仍未确认 -> 视为请求失败/被拒绝，清掉 pending
        3. 无 pending 时，反馈自己变化 -> 视为外部切换/直接切换
        """
        now = self.now_sec()

        # 第一次收到反馈
        if self.confirmed_posture is None:
            self.confirmed_posture = feedback_posture
            self.posture_enter_time = now
            self.time_in_posture = 0.0
            self.update_switch_cd(now)

            self.get_logger().info(
                f"[init] confirmed_posture={self.confirmed_posture}"
            )
            return

        # -----------------------------------------------------
        # 情况1：当前存在 pending，且服务器反馈到了 pending_posture
        # 这是“确认之前的请求”，不是第二次切换
        # -----------------------------------------------------
        if (
            self.pending_posture is not None
            and feedback_posture == self.pending_posture
        ):
            confirmed_now = feedback_posture
            old_confirmed = self.confirmed_posture

            self.confirmed_posture = confirmed_now

            # 关键点：
            # 把姿态进入时间设为 pending_since，而不是反馈到达的 now
            if self.pending_since is not None:
                self.posture_enter_time = self.pending_since
            else:
                self.posture_enter_time = now

            self.time_in_posture = max(0.0, now - self.posture_enter_time)
            self.update_switch_cd(now)

            self.get_logger().info(
                f"[confirm pending] {old_confirmed} -> {self.confirmed_posture}, "
                f"pending_delay={now - self.posture_enter_time:.3f}s"
            )

            self.clear_pending()
            return

        # ----------heat_de-------------------------------------------
        # 情况2：当前存在 pending，但服务器仍未反馈到 pending_posture
        # 这时不能把它当成又一次切换
        # 只检查是否超时
        # -----------------------------------------------------
        if self.pending_posture is not None:
            if (
                self.pending_since is not None
                and (now - self.pending_since) > self.pending_timeout
            ):
                self.get_logger().warn(
                    f"[pending timeout] request {self.pending_from} -> {self.pending_posture} "
                    f"not confirmed within {self.pending_timeout:.3f}s, "
                    f"treat as rejected/failed"
                )
                self.clear_pending()

            # confirmed posture 不变，继续累计 confirmed 的停留时间
            if self.posture_enter_time is not None:
                self.time_in_posture = max(0.0, now - self.posture_enter_time)
            else:
                self.time_in_posture = 0.0

            self.update_switch_cd(now)
            return

        # -----------------------------------------------------
        # 情况3：没有 pending，但反馈值自己变了
        # 说明是外部切换/服务器自主切换
        # -----------------------------------------------------
        if feedback_posture != self.confirmed_posture:
            old_confirmed = self.confirmed_posture
            self.confirmed_posture = feedback_posture
            self.posture_enter_time = now
            self.last_switch_time = now
            self.time_in_posture = 0.0
            self.update_switch_cd(now)

            self.get_logger().warn(
                f"[external change] {old_confirmed} -> {self.confirmed_posture}"
            )
            return

        # -----------------------------------------------------
        # 情况4：没有 pending，反馈也没变化，常规累计
        # -----------------------------------------------------
        if self.posture_enter_time is not None:
            self.time_in_posture = max(0.0, now - self.posture_enter_time)
        else:
            self.time_in_posture = 0.0

        self.update_switch_cd(now)

    # =========================================================
    # callbacks
    # =========================================================
    def auto_aim(self, msg: GimbalCmd) -> None:
        self.is_aim_locked = bool(msg.fire_advice)
        self.enemy_distance = float(msg.target_distance)
    def plan_callback(self, msg: Path) -> None:
        self.last_plan_time = self.now_sec()
        poses = msg.poses
        if len(poses) < 2:
            self.target_distance = 0.0
            return

        total_dist = 0.0
        for i in range(len(poses) - 1):
            p1 = poses[i].pose.position
            p2 = poses[i + 1].pose.position
            dx = p2.x - p1.x
            dy = p2.y - p1.y
            total_dist += math.hypot(dx, dy)

        self.target_distance = total_dist

    def get_effective_target_distance(self) -> float:
        now = self.now_sec()
        if self.last_plan_time is None:
            return 0.0

        if (now - self.last_plan_time) > self.plan_timeout:
            return 0.0
        return max(0.0, self.target_distance)

    def force_posture_callback(self, msg: Int8) -> None:
        self.force_posture = msg.data        
            

    def referee_callback(self, msg: Referee) -> None:
        remain_hp = msg.remain_hp
        max_hp = msg.max_hp
        bullet_cooling_speed = msg.bullet_cooling_speed
        shooter_heat_limit = msg.shooter_heat_limit
        shooter_heat_now = msg.shooter_heat_now
        remain_energy = msg.remain_energy
        stage_remain_time = msg.stage_remain_time

        enemy_visible = msg.health_state
        # 服务器反馈的当前姿态
        feedback_posture = int(msg.state_now)
        self.latest_game_progress = int(msg.game_progress)
        self.latest_referee_state = feedback_posture

        now = self.now_sec()

        # 比赛开始（game_progress 上升到 4）：重置一局内所有姿态计时
        if self.latest_game_progress == 4 and self.prev_game_progress != 4:
            self.reset_match_timers(now)
        self.prev_game_progress = self.latest_game_progress

        # 先用反馈更新 confirmed/pending/计时
        self.update_posture_timers(feedback_posture)

        # 统计一局内各姿态累计时长（仅 game_progress==4 期间）
        self.accumulate_posture_time(now, self.latest_game_progress)

        # 给 MPC 的 posture 用 effective_posture
        # 这样在 pending 期间，不会又按旧姿态再切一次
        state = SentryState(
            posture=int(self.get_effective_posture()),
            hp=remain_hp,
            heat=shooter_heat_now,
            time_in_posture=max(0.0, self.time_in_posture),
            switch_cd=max(0.0, self.switch_cd),
            posture_total_time_attack=self.posture_total_time[POSTURE_ATTACK],
            posture_total_time_defense=self.posture_total_time[POSTURE_DEFENSE],
            posture_total_time_move=self.posture_total_time[POSTURE_MOVE],
            posture_total_time_attack_pro=self.posture_total_time[POSTURE_ATTACK_PRO],
            posture_total_time_defense_pro=self.posture_total_time[POSTURE_DEFENSE_PRO],
            posture_total_time_move_pro=self.posture_total_time[POSTURE_MOVE_PRO],
        )

        obs = SentryObservation(
            enemy_visible=bool(enemy_visible),
            enemy_distance=max(0.0, self.enemy_distance),
            is_aim_locked=bool(self.is_aim_locked),
            target_distance=self.get_effective_target_distance(),
            force_posture=self.force_posture,  # 使用从外部话题接收的动态值
            remaining_time=max(0.0, float(stage_remain_time)),
            energy_feedback=float(min(max(remain_energy/100.0, 0.0), 1.25)),
        )
        action = 3
        cost = 0.0
        if msg.game_progress == 4 :
            action, cost = self.mpc.solve(state, obs)
        action = int(action)
        self.latest_best_action = action

        # 如果正在等待某次切换确认，则锁住 action，避免出现第二次切换
        if self.pending_posture is not None:
            final_action = self.pending_posture
        else:
            final_action = action

        # self.get_logger().info(
        #     f"feedback={feedback_posture}, "
        #     f"confirmed={self.confirmed_posture}, "
        #     f"pending={self.pending_posture}, "
        #     f"effective={self.get_effective_posture()}, "
        #     f"time_in_posture={self.time_in_posture:.3f}, "
        #     f"switch_cd={self.switch_cd:.3f}, "
        #     f"mpc_action={action}, final_action={final_action}, cost={cost}"
        # )

        self.request_posture_change(final_action)

        if self.panel is not None:
            now = self.now_sec()
            self.panel.update_game_progress(self.latest_game_progress)
            self.panel.add_state_sample(
                t_sec=now,
                referee_state_now=self.latest_referee_state,
                request_state_change=final_action,
                best_action=self.latest_best_action,
            )
            self.panel.add_cost_sample(self.mpc.last_action_costs)


def main(args=None):
    show_posture_ui = SHOW_POSTURE_UI

    if show_posture_ui:
        matplotlib.use("TkAgg")

    rclpy.init(args=args)
    referee_mpc_node = RefereeMPCNode(show_posture_ui=show_posture_ui)
    executor = MultiThreadedExecutor()
    executor.add_node(referee_mpc_node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        if referee_mpc_node.panel is not None:
            referee_mpc_node.panel.show()
        else:
            spin_thread.join()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        referee_mpc_node.destroy_node()
        rclpy.shutdown()
