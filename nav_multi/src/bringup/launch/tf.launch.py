from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    buff_x = LaunchConfiguration('buff_x')
    buff_y = LaunchConfiguration('buff_y')
    outpost_x = LaunchConfiguration('outpost_x')
    outpost_y = LaunchConfiguration('outpost_y')

    buff_x_cmd = DeclareLaunchArgument(
        'buff_x',
        default_value='0.0',
        description='Buff X'
    )

    buff_y_cmd = DeclareLaunchArgument(
        'buff_y',
        default_value='0.0',
        description='Buff Y'
    )

    outpost_x_cmd = DeclareLaunchArgument(
        'outpost_x',
        default_value='0.0',
        description='Outpost X'
    )

    outpost_y_cmd = DeclareLaunchArgument(
        'outpost_y',
        default_value='0.0',
        description='Outpost Y'
    )

    base_link_to_livox_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_livox',
        arguments=[
            '-0.165', '0.0', '-0.0',  # translation
            '0.0', '-0.0', '0.0', '1.0',  # rotation
            'aft_mapped', 'base_link'    # ?? 连到kf mppi会规划错误
        ]
    )

    aft_mapped_to_base_link_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='aft_mapped_to_base_link',
        arguments=[
            '0.0', '0.0', '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'aft_mapped', 'livox_frame'
        ]
    )

    map_to_odom_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=[
            '0.88', '-0.816', '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'map', 'odom'
        ]
    )

    map_to_buff_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_buff',
        arguments=[
            buff_x, buff_y, '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'map', 'buff'
        ]
    )

    map_to_outpost_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_outpost',
        arguments=[
            outpost_x, outpost_y, '0.0',  # translation
            '0.0', '0.0', '0.0', '1.0',  # rotation
            'map', 'outpost'
        ]
    )

    return LaunchDescription([
        buff_x_cmd,
        buff_y_cmd,
        outpost_x_cmd,
        outpost_y_cmd,
        # base_link_to_livox_node,
        # aft_mapped_to_base_link_node,  # 仿真由 Gazebo robot_state_publisher 广播倾斜的 livox_frame
        # map_to_odom_node,
        map_to_buff_node,
        map_to_outpost_node,
    ])
