import py_trees
from std_msgs.msg import Int8
from rclpy.node import Node
from py_trees.common import Status


class PubDec(py_trees.behaviour.Behaviour):
    def __init__(
        self,
        name: str,
        node: Node,
        topic_name: str,
        value_func,
        blackboard_keys: list[str] | None = None,
        qos: int = 10
    ):
        super().__init__(name)
        self.node = node
        self.topic_name = topic_name
        self.value_func = value_func

        self.blackboard = self.attach_blackboard_client()
        for key in (blackboard_keys or []):
            self.blackboard.register_key(key, py_trees.common.Access.READ)
        self.pub = self.node.create_publisher(Int8, self.topic_name, qos)

    def update(self):
        msg = Int8()
        try:
            msg.data = self.value_func(self.blackboard)
        except Exception as e:
            self.node.get_logger().error(
                f"[{self.name}] value_func error on topic {self.topic_name}: {e}"
            )
            msg.data = 0

        self.pub.publish(msg)
        return Status.SUCCESS
