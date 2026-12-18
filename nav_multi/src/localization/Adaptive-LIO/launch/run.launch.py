import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


RETRY_STARTUP_EXIT_CODE = 75  # EstimatorStartup::kRetryStartupExitCode


def launch_adaptive_lio(context, config_file, respawn):
    started = time.monotonic()
    retry_enabled = IfCondition(respawn).evaluate(context)

    def attempt(retry=False, extra_env=None):
        return Node(
            package='adaptive_lio',
            executable='adaptive_lio',
            name='adaptive_lio',
            output='screen',
            arguments=[
                '--config_file', config_file,
                f'--startup_elapsed_seconds={time.monotonic() - started:.6f}',
            ],
            additional_env=extra_env,
            on_exit=retry_initial_start if retry_enabled and not retry else None,
        )

    def retry_initial_start(event, context):
        if context.is_shutdown or event.returncode != RETRY_STARTUP_EXIT_CODE:
            return []
        trace_paths = {
            name: context.environment[name] + '.retry'
            for name in ('ADAPTIVE_LIO_IMU_TRACE', 'ADAPTIVE_LIO_OUTPUT_TRACE')
            if context.environment.get(name)
        }
        return [
            LogInfo(msg='Adaptive-LIO failed before first odometry. Retrying once within the startup deadline.'),
            attempt(retry=True, extra_env=trace_paths or None),
        ]

    return [attempt()]


def generate_launch_description():
    # 定义参数
    adaptive_lio_cfg_dir = LaunchConfiguration("adaptive_lio_cfg_dir")

    adaptive_lio_dir = get_package_share_directory("adaptive_lio")
    declare_adaptive_lio_cfg_dir = DeclareLaunchArgument(
        "adaptive_lio_cfg_dir",
        default_value=PathJoinSubstitution([adaptive_lio_dir, "config", "mapping_m.yaml"]),
        description="Path to the adaptive_lio config file",
    )
    rviz = LaunchConfiguration('rviz', default='true')
    respawn = LaunchConfiguration('respawn')

    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Set "true" to launch rviz')
    declare_respawn_cmd = DeclareLaunchArgument(
        'respawn',
        default_value='true',
        description='Retry once after a fault before the first odometry output')

    adaptive_lio_node = OpaqueFunction(
        function=launch_adaptive_lio,
        args=[adaptive_lio_cfg_dir, respawn],
    )

    # RVIZ 可视化节点
    
    rviz_group = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
           # arguments=['-d', '/home/sb/adaptive-lio/src/Adaptive-LIO/launch/rviz.rviz'],
            condition=IfCondition(rviz)
        )
    


    ld = LaunchDescription(
        [
            declare_rviz_cmd,
            declare_respawn_cmd,
            declare_adaptive_lio_cfg_dir,
            adaptive_lio_node,
            # rviz_group,
        ]
    )


    return ld
