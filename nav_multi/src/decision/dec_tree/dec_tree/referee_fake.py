import random
import time

import rclpy
from rclpy.node import Node

from referee_msg.msg import Referee
from std_msgs.msg import Int8


CATCH_TARGET_MIN = 0
CATCH_TARGET_MAX = 3

WHETHER_BUFF_ACTIVATE_MIN = 0
WHETHER_BUFF_ACTIVATE_MAX = 2

RUSH_HOME_MIN = 0
RUSH_HOME_MAX = 2


class Panel_Publisher(Node):

    def __init__(self, node_name="control_panel_pub"):
        super().__init__(node_name)

        self.game_state_publisher_ = self.create_publisher(
            Referee,
            "/Referee",
            10,
        )

        # 订阅串口发来的状态切换请求。
        self.request_state_sub_ = self.create_subscription(
            Int8,
            "/serial/request_state_change",
            self.request_state_change_callback,
            10,
        )

        # 10 Hz 发布，同时检查延迟状态切换。
        self.timer_period_sec = 0.1
        self.timer_ = self.create_timer(
            self.timer_period_sec,
            self.timer_callback,
        )

        self.game_state = Referee()
        self.reset_game_state()

        # 延迟切换相关。
        self.pending_state_now = None
        self.pending_apply_time = None

        # stage_remain_time 应按真实秒递减，而不是每次 10 Hz 回调都减 1。
        self.last_countdown_update_time = time.monotonic()
        self.countdown_accumulator = 0.0

    def reset_game_state(self):
        msg = self.game_state

        msg.remain_hp = 600
        msg.max_hp = 600

        msg.bullet_remaining_num_17mm = 400
        msg.bullet_cooling_speed = 40
        msg.shooter_heat_limit = 200
        msg.shooter_heat_now = 0

        msg.remain_energy = 100
        msg.health_state = 0
        msg.state_now = 0

        msg.stage_remain_time = 420
        msg.game_progress = 0

        msg.ally_outpost_hp = 1000
        msg.ally_base_hp = 5000

        msg.enemy_outpost_hp = 1000
        msg.enemy_base_hp = 5000

        msg.rfid_status = 0

        msg.fortress_status = 0
        msg.enemy_outpost_alive = 1
        msg.catch_hero = 0
        msg.catch_engineer = 0
        msg.rush_home = 0
        msg.bumpy_exist_enemy = 0
        msg.enemy_base_flower = 0
        msg.could_fire = 1

        # 允许值：0、1、2。
        msg.whether_buff_activate = 0

        msg.buff_status = 0
        msg.dart_status = 0

        msg.enemy_hero_invincible = 0
        msg.enemy_engineer_invincible = 0
        msg.enemy_infantry3_invincible = 0
        msg.enemy_infantry4_invincible = 0
        msg.enemy_sentry_invincible = 0

        self.last_countdown_update_time = time.monotonic()
        self.countdown_accumulator = 0.0

    def request_state_change_callback(self, msg: Int8):
        requested_state = int(msg.data)
        current_state = int(self.game_state.state_now)

        # 请求状态和当前已生效状态相同，不做任何事。
        if requested_state == current_state:
            return

        # 相同待切换请求不重复刷新延迟。
        if (
            self.pending_state_now is not None
            and requested_state == int(self.pending_state_now)
        ):
            return

        # 新的不同状态请求才重新开始随机延迟。
        delay = random.uniform(0.1, 1.0)

        self.pending_state_now = requested_state
        self.pending_apply_time = time.monotonic() + delay

        self.get_logger().info(
            f"Received new state change request: {requested_state}, "
            f"will apply after {delay:.3f}s"
        )

    def _apply_pending_state_if_needed(self):
        if self.pending_state_now is None or self.pending_apply_time is None:
            return

        now = time.monotonic()

        if now < self.pending_apply_time:
            return

        old_state = int(self.game_state.state_now)
        new_state = int(self.pending_state_now)

        self.game_state.state_now = new_state

        self.get_logger().info(
            f"Applied delayed state_now change: {old_state} -> {new_state}"
        )

        self.pending_state_now = None
        self.pending_apply_time = None

    def _sanitize_range(
        self,
        field_name: str,
        min_value: int,
        max_value: int,
    ):
        value = int(getattr(self.game_state, field_name))
        clamped = max(min_value, min(max_value, value))

        if value == clamped:
            return

        self.get_logger().warning(
            f"{field_name} out of range ({value}), clamp to {clamped}"
        )
        setattr(self.game_state, field_name, clamped)

    def _sanitize_message(self):
        self._sanitize_range(
            "catch_hero",
            CATCH_TARGET_MIN,
            CATCH_TARGET_MAX,
        )
        self._sanitize_range(
            "catch_engineer",
            CATCH_TARGET_MIN,
            CATCH_TARGET_MAX,
        )
        self._sanitize_range(
            "whether_buff_activate",
            WHETHER_BUFF_ACTIVATE_MIN,
            WHETHER_BUFF_ACTIVATE_MAX,
        )
        self._sanitize_range(
            "rush_home",
            RUSH_HOME_MIN,
            RUSH_HOME_MAX,
        )
       
                

    def _update_stage_countdown(self):
        now = time.monotonic()
        elapsed = max(0.0, now - self.last_countdown_update_time)
        self.last_countdown_update_time = now

        if (
            int(self.game_state.game_progress) != 4
            or int(self.game_state.stage_remain_time) <= 0
        ):
            self.countdown_accumulator = 0.0
            return

        self.countdown_accumulator += elapsed
        elapsed_seconds = int(self.countdown_accumulator)

        if elapsed_seconds <= 0:
            return

        self.countdown_accumulator -= elapsed_seconds

        remain = max(
            0,
            int(self.game_state.stage_remain_time) - elapsed_seconds,
        )
        self.game_state.stage_remain_time = remain

        if remain == 0:
            self.game_state.game_progress = 5
            self.countdown_accumulator = 0.0

    def timer_callback(self):
        self._apply_pending_state_if_needed()
        self._sanitize_message()
        self._update_stage_countdown()

        self.game_state_publisher_.publish(self.game_state)


def main(args=None):
    rclpy.init(args=args)

    node = Panel_Publisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
