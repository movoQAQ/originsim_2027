#该部分用于描述自瞄屏蔽



import py_trees
from py_trees.common import Status
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from .parameter import *
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from rclpy.node import Node
from rm_interfaces.msg import RequestAutoAimIgnore

class GimbalDec(py_trees.behaviour.Behaviour):
    def __init__(self, name: str,node:Node):
        super().__init__(name)
        self.node = node
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key("Referee", py_trees.common.Access.READ)

        self.gimbal_pub = self.node.create_publisher(
            RequestAutoAimIgnore,
            "/request_auto_aim_ignore",
            10
        )


    def update(self):       

        msg = RequestAutoAimIgnore()
        msg.data = []
        try:
            # 前哨站    
            # if self.blackboard.Referee.stage_remain_time > 360:
            #     msg.data.append(7)
            # 工程
            if self.blackboard.Referee.catch_engineer == 3:
                msg.data.append(2)
            msg.data.append(8)
        except Exception as e:
            self.node.get_logger().error(f"Error occurred while updating gimbal decision: {e}")


        self.gimbal_pub.publish(msg)

        return Status.SUCCESS