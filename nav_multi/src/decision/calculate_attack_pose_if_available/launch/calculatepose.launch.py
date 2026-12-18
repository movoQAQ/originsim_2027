from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription,TimerAction,DeclareLaunchArgument,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import LoadComposableNodes,ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
import os
import yaml

def generate_launch_description():
    chase_dir = get_package_share_directory('calculate_attack_pose_if_available')
    bringup_dir = get_package_share_directory('bringup')
    params_file = os.path.join(chase_dir, 'config', 'chase_params.yaml')
    global_config_file = os.path.join(bringup_dir, 'params', 'global_config.yaml')
    with open(global_config_file, 'r') as f:
        global_params = yaml.safe_load(f)
    our_color_yaml = global_params.get('our_color', global_params.get('self_color', 'red'))

    our_color = LaunchConfiguration('our_color', default='red')
    our_color_cmd = DeclareLaunchArgument(
        'our_color',
        default_value=str(our_color_yaml).lower(),
        description='Our color from global config'
    )


    decide_chase_pos = Node(
        package="calculate_attack_pose_if_available",
        executable="dec_shoot_and_pose",
        namespace='',
        emulate_tty = True,
        output="both",
        parameters=[params_file, {'our_color': our_color}],
    )


    return LaunchDescription(
        [
            our_color_cmd,
            decide_chase_pos,           
        ]
    )
    
