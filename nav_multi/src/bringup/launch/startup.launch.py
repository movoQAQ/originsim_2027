from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription,TimerAction,DeclareLaunchArgument,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import LoadComposableNodes,ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
import yaml
from launch.substitutions import PythonExpression
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('bringup')
    region_behavior_dir = get_package_share_directory('region_behavior')
    nav_params_file = os.path.join(bringup_dir, 'params', 'params.yaml')
    globol_config = os.path.join(bringup_dir, 'params', 'global_config.yaml')

    with open(globol_config,'r') as f:
        global_params = yaml.safe_load(f)
    use_fake_referee_yaml = global_params.get('use_fake_referee',True)
    self_color_yaml = str(global_params.get('self_color','red')).lower()

    # rviz 与 map 不分红蓝，全局各一份
    rviz_name = global_params.get('rviz', 'default_view.rviz')
    rviz_path = os.path.join(bringup_dir, 'rviz', rviz_name)

    map_name = global_params.get('map', '601_left.yaml')
    map_path = os.path.join(bringup_dir, 'map', map_name)

    # region_map 仍按红蓝二选一
    region_map_config = global_params.get('region_map', {})
    region_map_red_name = region_map_config.get('red')
    region_map_blue_name = region_map_config.get('blue')
    region_map_red_path = os.path.join(region_behavior_dir, 'config', region_map_red_name)
    region_map_blue_path = os.path.join(region_behavior_dir, 'config', region_map_blue_name)

    buff_cfg = global_params.get('buff', {})
    buff_red = buff_cfg.get('red',{})
    buff_blue = buff_cfg.get('blue',{})
    buff_red_x = buff_red.get('x',0.0)
    buff_red_y = buff_red.get('y',0.0)
    buff_blue_x = buff_blue.get('x',0.0)
    buff_blue_y = buff_blue.get('y',0.0)

    outpost_cfg = global_params.get('outpost', {})
    outpost_red = outpost_cfg.get('red', {})
    outpost_blue = outpost_cfg.get('blue', {})
    outpost_red_x = outpost_red.get('x', 0.0)
    outpost_red_y = outpost_red.get('y', 0.0)
    outpost_blue_x = outpost_blue.get('x', 0.0)
    outpost_blue_y = outpost_blue.get('y', 0.0)



    use_fake_referee = LaunchConfiguration('use_fake_referee', default='false')
    use_fake_referee_cmd = DeclareLaunchArgument(
        'use_fake_referee',
        default_value=str(use_fake_referee_yaml).lower(),
        description='Whether to use fake referee'
    )

    self_color = LaunchConfiguration('self_color', default='red')
    self_color_yaml_cmd = DeclareLaunchArgument(
        'self_color',
        default_value=str(self_color_yaml).lower(),
        description='Self Color'
    )

    container = ComposableNodeContainer(
        name='container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        parameters=[nav_params_file, {'autostart': True}],
    )
    
    tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('bringup')+"/launch/tf.launch.py"
        ),
        launch_arguments = {
            'buff_x': str(buff_red_x) if self_color_yaml == 'red' else str(buff_blue_x),
            'buff_y': str(buff_red_y) if self_color_yaml == 'red' else str(buff_blue_y),
            'outpost_x': str(outpost_red_x) if self_color_yaml == 'red' else str(outpost_blue_x),
            'outpost_y': str(outpost_red_y) if self_color_yaml == 'red' else str(outpost_blue_y),
        }.items()
    )

    livox_ros_driver2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('livox_ros_driver2')+"/launch/msg_MID360_launch.py"
        )
    )

    pointlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('point_lio_with_grid_map')+"/launch/point_lio.launch.py"
        ),
        #  launch_arguments={
        #                 'preprocess.blind':'2.0',
        #                   'point_filter_num': '4',  
        #                 #   'space_down_sample': 'True',
        #                   'filter_size_surf': '0.3',  
        #                   'filter_size_map': '0.3',
        #                   'pcd_save.pcd_save_en': 'True', 
        #                   }.items()
    )


    omni_dir = os.environ.get("ORIGINSIM_OMNI_DIR")
    lio_args = {"adaptive_lio_cfg_dir": os.path.join(omni_dir, "mapping_omni.yaml")} if omni_dir else {}
    ada_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('adaptive_lio')+"/launch/run.launch.py"
        ), launch_arguments=lio_args.items()
    )


    point_lio_rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace='',
        arguments=["-d", os.path.join(bringup_dir, 'rviz', 'loam_livox.rviz')],
        output="screen",
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    # 不分红蓝：只起一个 rviz，配置取自 global_config.yaml 的 rviz 字段
    start_rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace='',
        arguments=["-d", rviz_path],
        parameters=[{'use_sim_time': True}],
        output="screen",
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )


    referee_fake = Node(
            package="dec_tree",
            executable="referee_fake",
            namespace='',
            output="screen",
            condition=IfCondition(use_fake_referee),
    )

    dec = Node(
            package="dec_tree",
            executable="root",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
    )
    
    dec_radical = Node(
            package="dec_tree",
            executable="root_radical",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
        )
    
    dec_simple = Node(
            package="dec_tree",
            executable="root_simple",
            namespace='',
            output="both",
            parameters=[{'self_color': self_color}]
        )
    

    # 不分红蓝：地图只有一个来源，路径取自 global_config.yaml 的 map 字段
    load_map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('map_server'), 'launch', 'map_server.launch.py')),
        launch_arguments={
            'map': map_path,
            'use_sim_time': 'true',
            'params_file': nav_params_file,
        }.items(),
    )


    selected_region_map_path = (
        region_map_red_path if self_color_yaml == 'red' else region_map_blue_path
    )


    fake_baselink = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('fake_baselink')+"/launch/fake_baselink.launch.py"
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    rm_serial = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('rm_serial')+"/launch/rm_serial.launch.py"
        ),
        launch_arguments={'use_fake_referee': use_fake_referee , 'self_color' : self_color}.items()
    )

    localization_backend = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                get_package_share_directory('backend')+'/launch/backend.launch.py'
            ),
            launch_arguments={
                'pcd_file': os.path.join(bringup_dir, 'map', 'rmuc_2027.pcd'),
                'use_sim_time': 'true',
                'auto_initial_pose': 'true',
                'map_min_z': '0.02',
            }.items(),
        )


    state = Node(
        package="Sentry_state",
        executable="sentry_state",
        namespace='',
        output="both",
    )

    modify=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('modify_map_to_odom')+"/launch/modify.launch.py"
        )
    )

    calculatepose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('calculate_attack_pose_if_available')+"/launch/calculatepose.launch.py"
        ),
        launch_arguments={'our_color': self_color}.items()
    )

    region = Node(
        package="region_behavior",
        executable="region_behavior_node",
        namespace='',
        output="screen",
        parameters=[
            {'self_color': self_color},
            {'yaml_path': selected_region_map_path},
        ]
    )

    check_invincible = Node(
        package="check_invincible",
        executable="check_invincible",
        namespace='',
        output="screen",
       
    )

    
    return LaunchDescription(
        [
            use_fake_referee_cmd,
            self_color_yaml_cmd ,
            #modify,
            # livox_ros_driver2,  # 仿真测试禁用实车雷达驱动，由 Gazebo 提供
            localization_backend,
            # rm_serial,          # 仿真测试禁用实车串口，由 Gazebo rmoss_gz_base 接收 /cmd_vel_chassis
            # pointlio,
            ada_lio,
            container,
            referee_fake,
            tf,
            start_rviz,
            load_map_server,
            fake_baselink,
            # cmd_vel_speed_test,
            # region,
            # TimerAction(period=4.0, actions=[nav2]),
            # TimerAction(period=4.0, actions=[dec]),
            # TimerAction(period=8.0, actions=[dec_simple]),
            # TimerAction(period=8.0, actions=[check_invincible]),
            # TimerAction(period=8.0, actions=[calculatepose]),
            # TimerAction(period=8.0, actions=[state]),

        ]
    )
    


