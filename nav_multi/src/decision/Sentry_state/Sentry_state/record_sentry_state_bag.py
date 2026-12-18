import datetime
import os
import signal
import subprocess
from typing import List

import rclpy
from rclpy.node import Node


class SentryStateBagRecorder(Node):
    def __init__(self) -> None:
        super().__init__("sentry_state_bag_recorder")

        self.declare_parameter("output_parent_dir", ".")
        self.declare_parameter(
            "input_topics",
            ["/Referee", "/serial/process_gimbal", "/plan", "/force_posture"],
        )
        self.declare_parameter("output_topics", ["/serial/request_state_change"])

        parent_dir = str(self.get_parameter("output_parent_dir").value)
        input_topics = list(self.get_parameter("input_topics").value)
        output_topics = list(self.get_parameter("output_topics").value)

        topics = self._sanitize_topics(input_topics + output_topics)
        if not topics:
            raise RuntimeError("No valid topics configured for rosbag recording")

        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_name = f"Sentrystate_{timestamp}"
        output_path = os.path.join(parent_dir, bag_name)

        command = ["ros2", "bag", "record", "-o", output_path, *topics]
        self.get_logger().info(f"Start recording sentry state bag: {output_path}")
        self.get_logger().info(f"Topics: {topics}")

        self.recorder_process = subprocess.Popen(command)

    def _sanitize_topics(self, topics: List[str]) -> List[str]:
        clean_topics: List[str] = []
        seen = set()
        for topic in topics:
            if not isinstance(topic, str):
                continue
            t = topic.strip()
            if not t or t in seen:
                continue
            seen.add(t)
            clean_topics.append(t)
        return clean_topics

    def destroy_node(self) -> bool:
        if hasattr(self, "recorder_process") and self.recorder_process.poll() is None:
            self.get_logger().info("Stopping rosbag recorder...")
            self.recorder_process.send_signal(signal.SIGINT)
            try:
                self.recorder_process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warn("rosbag recorder did not exit in time, killing it")
                self.recorder_process.kill()
                self.recorder_process.wait()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SentryStateBagRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
