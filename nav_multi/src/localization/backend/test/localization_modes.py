"""Run after sourcing install/setup.bash. Uses a separate localhost ROS domain."""
import os
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

PKG = 'backend'


def exercise(directory, enabled, moving=False, mode='gtsam'):
    # Non-symmetric three-plane scene. True map->odom translation is +1 m.
    rng = np.random.default_rng(123)
    points = rng.uniform([-3, -3, -1, 1], [4, 5, 2, 2], (6000, 4)).astype('float32')
    points[:2000, 0] = 4
    points[2000:4000, 1] = 5
    points[4000:, 2] = -1
    pcd = directory / 'map.pcd'
    with pcd.open('wb') as f:
        f.write(b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                b'COUNT 1 1 1 1\nWIDTH 6000\nHEIGHT 1\nPOINTS 6000\nDATA binary\n')
        f.write(points.tobytes())
    points[:, 0] -= 1
    if enabled:
        points[:, :2] = points[:, [1, 0]] * [1., -1.]
    fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(['x', 'y', 'z', 'intensity'])]
    n = rclpy.create_node('factor_test')
    clock = n.get_clock()
    static = StaticTransformBroadcaster(n)
    tf = TransformStamped()
    tf.header.frame_id = 'odom'
    tf.child_frame_id = 'aft_mapped'
    tf.transform.rotation.w = 1.
    static.sendTransform(tf)
    phases, poses, transforms = [], [], []
    n.create_subscription(String, '/localization/status', lambda m: phases.append(m.data),
                          QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(PoseWithCovarianceStamped, '/initpose', poses.append, 10)
    n.create_subscription(TFMessage, '/tf', lambda m: transforms.extend(
        t.transform for t in m.transforms if t.child_frame_id == 'odom'), 100)
    seed = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    laser = n.create_publisher(PointCloud2, '/livox/scan', 10)
    uwb = n.create_publisher(PoseStamped, '/uwb_pose', 10)
    health = n.create_publisher(String, '/odom/status',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    args = [str(Path(get_package_prefix(PKG)) / 'lib' / PKG / (PKG+'_node')),
            '--ros-args', '--params-file', get_package_share_directory(PKG)+'/config/backend.yaml',
            '-p', 'pcd_file:='+str(pcd), '-p', 'enable_tf_modify:=false', '-p', 'backend.type:='+mode,
            '-p', 'backend.keyframe.max_interval:=0.15',
            '-p', 'num_threads:=2', '-p', 'min_target_points:=100', '-p', 'accumulation_frames:=1']
    if enabled:
        args.extend(['-p', 'uwb.enabled:=true', '-p', 'uwb.effective_rate_hz:=0.0', '-p', 'uwb.antenna_position_body.x:=0.2',
                     '-p', 'uwb.zero_pose.yaw_deg:=90.0'])
    if moving:
        args.extend(['-p', 'yaw_search_range_deg:=5.0','-p', 'yaw_search_step_deg:=5.0'])
    log = directory / 'node.log'
    with log.open('w') as f:
        proc = subprocess.Popen(args, stdout=f, stderr=f, cwd=directory)

    def wait(condition, seconds=4.):
        end = time.monotonic()+seconds
        while not condition():
            if proc.poll() is not None or time.monotonic() > end:
                raise AssertionError((phases, len(poses), len(transforms), log.read_text()[-900:]))
            rclpy.spin_once(n, timeout_sec=.01)

    def drain(seconds):
        until = time.monotonic()+seconds
        wait(lambda: time.monotonic() >= until)

    def scan(offset=0):
        cloud = points.copy()
        cloud[:, 0] += offset
        msg = point_cloud2.create_cloud(Header(frame_id='odom', stamp=clock.now().to_msg()),
                                        fields, cloud)
        laser.publish(msg)
        return msg

    def position(x, age=0.):
        m = PoseStamped()
        m.header.frame_id = 'uwb'
        m.header.stamp = (clock.now()-rclpy.duration.Duration(seconds=age)).to_msg()
        m.pose.position.x = .2 if enabled else 0.
        m.pose.position.y = -x
        m.pose.position.z = 30.
        uwb.publish(m)
        return m

    try:
        wait(lambda: phases and seed.get_subscription_count() and laser.get_subscription_count()
             and (not enabled or uwb.get_subscription_count()))
        assert bool(uwb.get_subscription_count()) == enabled
        scan()
        position(1.4, 3.)
        drain(.35)
        waiting = 'WAIT_UWB' if enabled else 'WAIT_INITIALPOSE'
        assert phases == [waiting] and not transforms and not poses
        if enabled:
            if moving:
                # Five fixes along 4 m, 90 degree rotation between odom and map.
                for x in [-4., -3., -2., -1., 0.]:
                    tf.transform.translation.y = -x
                    static.sendTransform(tf)
                    drain(.08)
                    position(x+1.)
                    drain(.08)
            else:
                position(1.)
            wait(lambda: phases[-1] == 'INITIALIZING_UWB')
        else:
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.pose.pose.orientation.w = 1.
            m.pose.pose.position.x = 1.08
            seed.publish(m)
            wait(lambda: phases[-1] == 'INITIALIZING')
        scan(24)
        drain(.35)
        assert not transforms and not poses
        if enabled:
            scan()
            wait(lambda: phases[-1] == 'RECOVERING')
            assert not poses and not transforms
        msg = scan()
        wait(lambda: len(poses) == 1 and transforms and phases[-1] == 'NORMAL')
        assert abs(transforms[-1].translation.x-1.) < .05
        laser.publish(msg)
        drain(.32)
        assert len(poses) == 1
        scan()
        wait(lambda: len(poses) == 2)
        drain(.08)
        x = transforms[-1].translation.x
        position(1.4, 2.)
        position(50.)
        drain(.15)
        assert abs(transforms[-1].translation.x-x) < 1e-6
        obs = position(x+.2)
        drain(.15)
        actual = transforms[-1]
        shift = actual.translation.x-x
        if enabled and mode == 'gtsam':
            assert 0.001 < shift < .15, shift
        else:
            assert abs(shift-(.2*.01/.0325 if enabled else 0.)) < .005, shift
        assert abs(actual.translation.z) < .05 and abs(abs(actual.rotation.z)-(.7071 if enabled else 0.)) < .03
        uwb.publish(obs)
        drain(.1)
        assert abs(transforms[-1].translation.x-actual.translation.x) < 1e-6
        for i in range(3):
            scan(24)
            drain(.32)
        wait(lambda: phases[-1] == 'SUSPECT')
        assert len(poses) == 2
        if enabled:
            position(1.)
            wait(lambda: phases[-1] == 'INITIALIZING_UWB')
            drain(.1)
            assert abs(transforms[-1].translation.x-actual.translation.x) < 1e-6
        scan()
        wait(lambda: phases[-1] == 'RECOVERING')
        assert len(poses) == 2
        assert abs(transforms[-1].translation.x-actual.translation.x) < 1e-6
        scan()
        wait(lambda: len(poses) == 3 and phases[-1] == 'NORMAL')
        health.publish(String(data='{"phase":"FAULT"}'))
        wait(lambda: phases[-1] == waiting)
        drain(.1)
        count = len(transforms)
        scan()
        drain(.3)
        assert count == len(transforms)
        print('PASS', mode, 'uwb=', enabled, 'shift=', round(shift, 4), phases)
    finally:
        proc.terminate()
        proc.wait(timeout=10)
        n.destroy_node()


if __name__ == '__main__':
    os.environ['ROS_DOMAIN_ID'] = str(160 + os.getpid() % 50)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            for state in [False, True]:
                exercise(Path(tmp), state)
            exercise(Path(tmp), True, moving=True)
            exercise(Path(tmp), False, mode='simple')
            exercise(Path(tmp), True, mode='simple')
    finally:
        rclpy.shutdown()
