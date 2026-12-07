import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    sensor = value('frame_id')
    overrides = {
        'frame_id': sensor, 'target_frame': value('target_frame'),
        'poll_rate_hz': ParameterValue(LaunchConfiguration('poll_rate_hz'), value_type=float),
        'measurement_mode': value('measurement_mode')}
    # Serial defaults belong to the YAML. Do not replace them with an empty
    # port or a different baud rate when the caller supplies no override.
    if value('port'):
        overrides['port'] = value('port')
    if value('baud_rate'):
        overrides['baud_rate'] = ParameterValue(LaunchConfiguration('baud_rate'), value_type=int)
    result = [Node(package='hb_robot_baumer', executable='baumer_oxe7_node.py', output='screen',
                   parameters=[value('config'), overrides])]
    if value('publish_mount_tf').lower() == 'true':
        parent = value('parent_frame')
        names = ('mount_x', 'mount_y', 'mount_z', 'mount_roll', 'mount_pitch', 'mount_yaw')
        if not parent or parent == sensor or any(not value(n) for n in names):
            raise RuntimeError('Mount TF requires parent_frame and all six measured mount_* values; no guessed identity TF')
        if not all(math.isfinite(float(value(n))) for n in names):
            raise RuntimeError('Mount TF values must be finite metres/radians')
        args = []
        for flag, name in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), names):
            args += ['--'+flag, value(name)]
        args += ['--frame-id', parent, '--child-frame-id', sensor]
        result.append(Node(package='tf2_ros', executable='static_transform_publisher',
                           name='baumer_mount_tf', arguments=args, output='screen'))
    return result


def generate_launch_description():
    defaults = dict(config=str(Path(get_package_share_directory('hb_robot_baumer'))/'config/baumer.yaml'),
                    port='', baud_rate='', poll_rate_hz='50.0', measurement_mode='gap_width',
                    frame_id='baumer_link', target_frame='', publish_mount_tf='false', parent_frame='',
                    mount_x='', mount_y='', mount_z='', mount_roll='', mount_pitch='', mount_yaw='')
    descriptions = {
        'port': 'Optional serial port override; empty uses config/baumer.yaml (/dev/ttyUSB0).',
        'baud_rate': 'Optional baud rate override; empty uses config/baumer.yaml (57600).'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=descriptions.get(k, ''))
                              for k, v in defaults.items()]+[OpaqueFunction(function=nodes)])
