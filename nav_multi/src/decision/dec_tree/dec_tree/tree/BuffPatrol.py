import time

from py_trees.common import Status

from .Patrol import Patrol


class BuffPatrol(Patrol):
    def __init__(
        self,
        name,
        node,
        nav,
        points_key=None,
        leave_timeout=20.0,
    ):
        super().__init__(
            name=name,
            node=node,
            nav=nav,
            random=0,
            points_key=points_key,
        )
        self.leave_timeout = leave_timeout
        self.holding_at_buff = False
        self.hold_deadline = 0.0
        self.timeout_latched = False

    def init_dec(self):
        super().init_dec()
        self.holding_at_buff = False
        self.hold_deadline = 0.0

    def _should_leave_buff(self):
        return self.blackboard.Referee.buff_status == 2

    def _clear_timeout_latch_if_needed(self):
        if self.timeout_latched and self.blackboard.Referee.buff_status != 1:
            self.timeout_latched = False

    def update(self):
        if not self.points:
            try:
                self._load_points()
            except KeyError:
                self.node.get_logger().warn(
                    f"yaml blackboard data for '{self.name}' is not ready yet"
                )
                return Status.FAILURE

        self._clear_timeout_latch_if_needed()

        # 超时后如果 buff_status 还保持 1，则持续拒绝重新进入，直到状态变化
        if self.timeout_latched:
            self.node.get_logger().warn(
                f"{self.name}: buff hold timed out, wait for buff_status to change"
            )
            return Status.FAILURE

        if self.blackboard.dec_now != self.name:
            self.init_dec()
            self.blackboard.goal = self.point_pos_now
            self.node.get_logger().info(
                "%s: send goal x:%f y:%f"
                % (self.name, self.point_pos_now["x"], self.point_pos_now["y"])
            )
            return Status.SUCCESS

        if self.blackboard.running.data is True:
            self.node.get_logger().info(f"{self.name}: running")
            return Status.SUCCESS

        if self.holding_at_buff:
            if self._should_leave_buff():
                self.node.get_logger().info(
                    f"{self.name}: buff activated, leave buff subtree"
                )
                self.holding_at_buff = False
                self.hold_deadline = 0.0
                return Status.FAILURE

            if time.time() > self.hold_deadline:
                self.node.get_logger().warn(
                    f"{self.name}: buff hold timeout, leave buff subtree"
                )
                self.holding_at_buff = False
                self.hold_deadline = 0.0
                self.timeout_latched = True
                return Status.FAILURE

            self.node.get_logger().info(f"{self.name}: holding for buff trigger")
            return Status.SUCCESS

        if self.blackboard.reach_goal:
            self.holding_at_buff = True
            self.hold_deadline = time.time() + self.leave_timeout
            self.node.get_logger().info(
                f"{self.name}: reached buff point, wait for buff_status == 2 or timeout"
            )
            return Status.SUCCESS

        self.blackboard.goal = self.point_pos_now
        self.node.get_logger().info(
            "%s: send goal x:%f y:%f"
            % (self.name, self.point_pos_now["x"], self.point_pos_now["y"])
        )
        return Status.SUCCESS