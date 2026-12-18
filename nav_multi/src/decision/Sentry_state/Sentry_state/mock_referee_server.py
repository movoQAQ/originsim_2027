import rclpy
from rclpy.node import Node
import signal
import subprocess

from referee_msg.msg import Referee
from std_msgs.msg import Int8


class MockRefereeServer(Node):
    def __init__(self) -> None:
        super().__init__("mock_referee_server")

        self.declare_parameter("source_referee_topic", "/Referee_raw")
        self.declare_parameter("publish_topic", "/Referee")
        self.declare_parameter("request_topic", "/serial/request_state_change")
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("bag_path", "/home/sb/origin_nav2026_developing/Sentrystate_20260510_140320")
        self.declare_parameter("bag_loop", False)
        self.declare_parameter("bag_rate", 1.0)

        self.declare_parameter("remain_hp", 400)
        self.declare_parameter("max_hp", 400)
        self.declare_parameter("bullet_remaining_num_17mm", 500)
        self.declare_parameter("bullet_cooling_speed", 30)
        self.declare_parameter("shooter_heat_limit", 260)
        self.declare_parameter("shooter_heat_now", 200)
        self.declare_parameter("remain_energy", 100)
        self.declare_parameter("health_state", 1)
        self.declare_parameter("stage_remain_time", 420)
        self.declare_parameter("game_progress", 4)
        self.declare_parameter("state_now_init", 2)

        source_referee_topic = str(self.get_parameter("source_referee_topic").value)
        publish_topic = str(self.get_parameter("publish_topic").value)
        request_topic = str(self.get_parameter("request_topic").value)
        publish_hz = float(self.get_parameter("publish_hz").value)
        bag_path = str(self.get_parameter("bag_path").value).strip()
        bag_loop = bool(self.get_parameter("bag_loop").value)
        bag_rate = float(self.get_parameter("bag_rate").value)

        self.msg = Referee()
        self.msg.remain_hp = int(self.get_parameter("remain_hp").value)
        self.msg.max_hp = int(self.get_parameter("max_hp").value)
        self.msg.bullet_remaining_num_17mm = int(
            self.get_parameter("bullet_remaining_num_17mm").value
        )
        self.msg.bullet_cooling_speed = int(self.get_parameter("bullet_cooling_speed").value)
        self.msg.shooter_heat_limit = int(self.get_parameter("shooter_heat_limit").value)
        self.msg.shooter_heat_now = int(self.get_parameter("shooter_heat_now").value)
        self.msg.remain_energy = int(self.get_parameter("remain_energy").value)
        self.msg.health_state = int(self.get_parameter("health_state").value)
        self.msg.state_now = int(self.get_parameter("state_now_init").value)
        self.msg.stage_remain_time = int(self.get_parameter("stage_remain_time").value)
        self.msg.game_progress = int(self.get_parameter("game_progress").value)

        self.publisher = self.create_publisher(Referee, publish_topic, 10)
        self.referee_source_subscription = self.create_subscription(
            Referee,
            source_referee_topic,
            self.source_referee_callback,
            10,
        )
        self.subscription = self.create_subscription(
            Int8,
            request_topic,
            self.request_callback,
            10,
        )

        period = 1.0 / max(publish_hz, 1.0)
        self.timer = self.create_timer(period, self.publish_referee)

        self.bag_play_process = None
        if bag_path:
            self.bag_play_process = self._start_bag_play(
                bag_path=bag_path,
                source_referee_topic=source_referee_topic,
                loop=bag_loop,
                rate=bag_rate,
            )

        self.get_logger().info(
            f"Mock referee server started. source={source_referee_topic}, "
            f"publish={publish_topic}, request={request_topic}, "
            f"state_now_init={self.msg.state_now}"
        )

    def _start_bag_play(
        self,
        bag_path: str,
        source_referee_topic: str,
        loop: bool,
        rate: float,
    ) -> subprocess.Popen:
        command = [
            "ros2",
            "bag",
            "play",
            bag_path,
            "--remap",
            f"/Referee:={source_referee_topic}",
        ]
        if loop:
            command.append("-l")
        if abs(rate - 1.0) > 1e-9:
            command.extend(["-r", str(rate)])

        self.get_logger().info(f"Start bag play: {bag_path}")
        self.get_logger().info(f"Remap /Referee -> {source_referee_topic}")
        return subprocess.Popen(command)

    def source_referee_callback(self, msg: Referee) -> None:
        old_state = int(self.msg.state_now)
        self.msg = msg
        self.msg.state_now = old_state

    def request_callback(self, msg: Int8) -> None:
        target = int(msg.data)
        if target < 0:
            return
        old_state = int(self.msg.state_now)
        self.msg.state_now = target
        self.get_logger().info(f"Apply request_state_change: {old_state} -> {self.msg.state_now}")

    def publish_referee(self) -> None:
        self.publisher.publish(self.msg)

    def destroy_node(self) -> bool:
        if self.bag_play_process is not None and self.bag_play_process.poll() is None:
            self.get_logger().info("Stopping rosbag play process...")
            self.bag_play_process.send_signal(signal.SIGINT)
            try:
                self.bag_play_process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warn("rosbag play did not exit in time, killing it")
                self.bag_play_process.kill()
                self.bag_play_process.wait()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockRefereeServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
