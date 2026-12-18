# 通用到点决策，当到点与一个话题强相关时可用

import py_trees
from std_msgs.msg import Bool
from rclpy.node import Node
from py_trees.common import Status

class ReachGoalDec(py_trees.behaviour.Behaviour):
    """
    通用 Bool 话题决策模板类

    功能：
    - 每 tick 判断 condition()
    - condition 为 True，则发布 Bool(True)
    - condition 为 False，则发布 Bool(False)
    """

    def __init__(
        self,
        name: str,
        node: Node,
        topic_name: str,
        condition,
        qos: int = 10
    ):
        super().__init__(name)

        self.node = node
        self.topic_name = topic_name
        self.condition = condition

        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key("reach_goal", py_trees.common.Access.READ)
        self.blackboard.register_key("dec_now", py_trees.common.Access.READ)
        self.pub = self.node.create_publisher(Bool, self.topic_name, qos)

    def update(self):
        msg = Bool()

        try:
            msg.data = bool(self.condition(self.blackboard) and self.blackboard.reach_goal)

        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] condition error on topic {self.topic_name}: {e}"
            )
            msg.data = False

        self.pub.publish(msg)
        return Status.SUCCESS