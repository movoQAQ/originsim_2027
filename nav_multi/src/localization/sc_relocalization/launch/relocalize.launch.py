"""12_3whr 场地 SC 重定位一键启动。

链路：MID360 驱动 -> Adaptive-LIO(/livox/scan + odom->aft_mapped) -> bringup/tf
      -> sc_relocalization(map->odom) -> map_server(12_3whr 2D 图) -> RViz

故意不包含 modify_map_to_odom：它会和 sc_relocalization 抢 map->odom。
如果整车已经用 bringup startup.launch.py 起过，不要再跑本文件。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_MAP_PATH = '/home/sb/nav2027_origin/2026_11_26.pcd_db'


def generate_launch_description():
    sc_share = get_package_share_directory('sc_relocalization')
    bringup_share = get_package_share_directory('bringup')

    default_map_path = DEFAULT_MAP_PATH
    default_config_path = os.path.join(sc_share, 'config', 'relocalization.yaml')
    default_map_2d = os.path.join(bringup_share, 'map', '12_3whr.yaml')
    default_params = os.path.join(bringup_share, 'params', 'params.yaml')
    default_rviz_cfg = os.path.join(bringup_share, 'rviz', 'default_view.rviz')

    map_path = LaunchConfiguration('map_path')
    config_path = LaunchConfiguration('config_path')
    map_2d = LaunchConfiguration('map_2d')
    use_map_server = LaunchConfiguration('use_map_server')
    use_rviz = LaunchConfiguration('use_rviz')

    livox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('livox_ros_driver2'),
                'launch',
                'msg_MID360_launch.py',
            )
        )
    )

    lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('adaptive_lio'),
                'launch',
                'run.launch.py',
            )
        ),
        launch_arguments={'rviz': 'false'}.items(),
    )

    tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'tf.launch.py')
        )
    )

    sc = Node(
        package='sc_relocalization',
        executable='sc_relocalization_node',
        name='sc_relocalization_node',
        output='screen',
        parameters=[{
            'map_path': map_path,
            'config_path': config_path,
        }],
    )

    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('map_server'),
                'launch',
                'map_server.launch.py',
            )
        ),
        condition=IfCondition(use_map_server),
        launch_arguments={
            'map': map_2d,
            'params_file': default_params,
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', default_rviz_cfg],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value=default_map_path),
        DeclareLaunchArgument('config_path', default_value=default_config_path),
        DeclareLaunchArgument('map_2d', default_value=default_map_2d),
        DeclareLaunchArgument('use_map_server', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        livox,
        lio,
        tf,
        sc,
        map_server,
        rviz_node,
    ])
