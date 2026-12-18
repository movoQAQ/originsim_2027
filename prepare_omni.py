"""Generate the run-specific Sentry250 SDF, navigation TF and single-LiDAR config."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from sdformat_tools.xmacro4sdf import XMLMacro4sdf


def plugin(model, filename, name, **options):
    node = ET.SubElement(model, 'plugin', filename=filename, name='gz::sim::systems::' + name)
    for key, value in options.items():
        ET.SubElement(node, key).text = str(value)
    return node


def prepare(out):
    sim = Path(get_package_share_directory('rmu_gazebo_simulator'))
    desc = Path(get_package_share_directory('pb2025_robot_description'))
    macro = XMLMacro4sdf()
    macro.set_xml_file(str(desc / 'resource/xmacro/pb2025_sentry_robot.sdf.xmacro'))
    macro.generate({'global_initial_color': 'red'})
    reference = ET.fromstring(macro.to_string()).find('model')
    tree = ET.parse(sim / 'resource/models/sentry250/model.sdf')
    model = tree.find('model')
    # The existing controller measures chassis yaw relative to the turret.
    # Sentry250 has the opposite parent/child order, hence the negative axis.
    yaw = model.find("joint[@name='yaw_large']")
    yaw.set('name', 'gimbal_yaw_joint')
    yaw.find('axis/xyz').text = '0 0 -1'
    yaw.find('axis/dynamics/damping').text = '0.2'
    model.find("joint[@name='yaw_small']").set('name', 'small_pan')
    for old, new in [('base_link', 'chassis'), ('mid360', 'livox_frame')]:
        model.find(f"link[@name='{old}']").set('name', new)
        for tag in ('parent', 'child'):
            for elem in model.findall('joint/' + tag):
                if elem.text == old:
                    elem.text = new

    # Optical center is 47 mm above the tilted MID360 mounting plane.
    lidar = reference.find(".//sensor[@name='mid360_lidar']")
    lidar.find('pose').text = '0 0 0.047 0 0 0'
    model.find("link[@name='livox_frame']").append(lidar)
    xyz = [0.1235, -0.11, 0.1865 + 0.047 * math.cos(math.pi / 6)]
    center = ' '.join(map(str, xyz))
    imu = ET.SubElement(model, 'link', name='aft_mapped')
    ET.SubElement(imu, 'pose').text = center + ' 0 0 0'
    imu.append(ET.fromstring('<inertial><mass>0.001</mass><inertia><ixx>1e-6</ixx>'
                             '<iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>'))
    imu.append(reference.find(".//sensor[@name='mid360_imu']"))
    model.append(ET.fromstring('<joint name="imu_mount" type="fixed">'
                              '<parent>turntable</parent><child>aft_mapped</child></joint>'))
    drive = reference.find("plugin[@filename='SwerveDrive']")
    ET.SubElement(drive, 'omni').text = 'true'
    for key, value in dict(front_left_joint='drive_fl', front_right_joint='drive_fr',
                           rear_left_joint='drive_rl', rear_right_joint='drive_rr',
                           wheel_radius='0.062', wheelbase='0.3309259736',
                           track_width='0.3309259736', wheel_acceleration='130').items():
        drive.find(key).text = value
    model.append(drive)
    model.append(reference.find("plugin[@name='gz::sim::systems::JointController']"))
    states = plugin(model, 'gz-sim-joint-state-publisher-system', 'JointStatePublisher')
    for joint in ['gimbal_yaw_joint', 'roll_fold', 'small_pan', 'pitch',
                  'drive_fl', 'drive_fr', 'drive_rl', 'drive_rr']:
        ET.SubElement(states, 'joint_name').text = joint
    for joint, kp, kd, limit in [('roll_fold', 100, 5, 27), ('small_pan', 35, 1, 10),
                                 ('pitch', 20, 0.5, 10)]:
        plugin(model, 'gz-sim-joint-position-controller-system', 'JointPositionController',
               joint_name=joint, p_gain=kp, i_gain=0, d_gain=kd, cmd_max=limit,
               cmd_min=-limit, initial_position=0)
    tree.write(out / 'omni.sdf', encoding='utf-8')

    # Publish only navigation frames, keeping the 112 passive rollers out of ROS TF.
    inverse = ' '.join(str(-v) for v in xyz)
    (out / 'omni.urdf').write_text(f"""<robot name="sentry250">
      <link name="aft_mapped"/><link name="base_link"/><link name="livox_frame"/>
      <link name="chassis"/>
      <joint name="aft_to_base_link" type="fixed"><parent link="aft_mapped"/>
        <child link="base_link"/><origin xyz="{inverse}"/></joint>
      <joint name="livox_joint" type="fixed"><parent link="aft_mapped"/>
        <child link="livox_frame"/><origin rpy="0 {math.pi/6} 0"/></joint>
      <joint name="gimbal_yaw_joint" type="continuous"><parent link="base_link"/>
        <child link="chassis"/><axis xyz="0 0 1"/></joint>
    </robot>""")
    config = Path(__file__).parent / 'nav_multi/src/localization/Adaptive-LIO/config/mapping_m.yaml'
    data = yaml.safe_load(config.read_text())
    data['common']['fusion_aft_to_base_xyzrpy'] = [-v for v in xyz] + [0, 0, 0]
    data['common']['aux_lidar_topic'] = ''
    data['aux_lidar']['enable_bundle_fusion'] = False
    (out / 'mapping_omni.yaml').write_text(yaml.safe_dump(data, sort_keys=False))
    bridge = yaml.safe_load((sim / 'config/ros_gz_bridge.yaml').read_text())
    topics = {'/Odometry', '/joint_states', '/livox/lidar/pointcloud'}
    (out / 'bridge.yaml').write_text(yaml.safe_dump([b for b in bridge if b['ros_topic_name'] in topics]))


if __name__ == '__main__':
    prepare(Path(sys.argv[1]))
