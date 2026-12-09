"""Isolated profile campaign, configured by config/experiment.yaml."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def _boolean(value):
    if isinstance(value, bool):
        return value
    if value in ('true', 'false'):
        return value == 'true'
    raise ValueError(f'Expected true/false, got {value!r}')


def _launch_nodes(context):
    path = Path(LaunchConfiguration('experiment_config').perform(context))
    with path.open() as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(document.get('experiment'), dict):
        raise ValueError(f'{path}: expected experiment settings and node ros__parameters scopes')

    def parameters(node):
        section = document.get(node, document.get('/' + node))
        if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
            raise ValueError(f'{path}: expected {node}.ros__parameters')
        return dict(section['ros__parameters'])

    def override(name, default, convert):
        value = LaunchConfiguration(name).perform(context)
        return convert(default if value == '' else value)

    settings = document['experiment']
    profile = parameters('inspect_profile_server')
    profile['workpiece_collision_extension_m'] = override(
        'workpiece_collision_extension_m', profile.get('workpiece_collision_extension_m', 0.02), float)
    task = parameters('task_state_server')
    capture = parameters('capture_cut_environment')
    environment = override('get_env_collision_objects', profile['get_env_collision_objects'], _boolean)
    start_task = override('start_task_state', settings['start_task_state'], _boolean)
    udp_only = override('inspection_udp_only', settings.get('inspection_udp_only', True), _boolean)
    clock = {'use_sim_time': override('use_sim_time', settings['use_sim_time'], _boolean)}
    frame = override('scene_base_frame', settings['scene_base_frame'], str)
    home = override('inspection_home_state', settings.get('inspection_home_state', 'inspection_home'), str)
    if not home.strip():
        raise ValueError('inspection_home_state must be a nonempty SRDF named state')
    voxel = override('inspection_environment_voxel_size_m', capture['inspection_voxel_size_m'], float)
    if not frame or not 0.01 <= voxel <= 0.2:
        raise ValueError('scene_base_frame must be nonempty; inspection voxel edge must be 0.01..0.2 m')
    families = profile.get('profile_families')
    names = profile.get('profile_names', [])
    if not isinstance(families, list) or not families or not all(isinstance(f, str) for f in families):
        raise ValueError('profile_families must be a nonempty list of section classes')
    if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
        raise ValueError('profile_names must be a list of exact profile names, or []')
    # ROS launch cannot infer the element type of an empty array. The C++ node
    # declares the same empty string-array default; omit only that empty override.
    if not names:
        profile.pop('profile_names', None)
    profile['expected_profile'] = ParameterValue(profile.get('expected_profile', ''), value_type=str)
    profile.update(get_env_collision_objects=environment, scene_base_frame=frame,
                   skip_inspection_motion=False, require_plan_approval=True, inspection_home_state=ParameterValue(home, value_type=str))
    capture.update(inspection_environment_frame=frame, inspection_voxel_size_m=voxel)

    moveit = (MoveItConfigsBuilder('hb_robot', package_name='hb_robot_moveit_config')
              .robot_description(file_path='config/hb_robot.urdf.xacro')
              .robot_description_semantic(file_path='config/hb_robot.srdf')
              .robot_description_kinematics(file_path='config/kinematics.yaml')
              .to_moveit_configs())
    actions = [LogInfo(msg=f'Profile experiment: config={path}; environment={environment}; '
                       f'voxel_m={voxel}; families={families}; motion approval required; '
                       'send /inspect_profile to begin.')]
    if start_task:
        actions.append(Node(package='hb_robot_skills', executable='task_state_server',
                            name='task_state_server', output='screen', parameters=[task, clock]))
    if environment:
        actions.append(Node(package='hb_robot_perception', executable='capture_cut_environment_node',
                            name='capture_cut_environment', output='screen', parameters=[capture, clock]))
    actions.append(Node(package='hb_robot_skills', executable='inspect_profile_server',
                        name='inspect_profile_server', output='screen',
                        additional_env=({'FASTRTPS_DEFAULT_PROFILES_FILE': str(
                            Path(get_package_share_directory('hb_robot_skills')) / 'config/profile_udp.xml')}
                            if udp_only else {}),
                        parameters=[moveit.robot_description, moveit.robot_description_semantic,
                                    moveit.robot_description_kinematics, profile, clock]))
    actions.append(LogInfo(msg=f'InspectProfile DDS: udp_only={udp_only}; bounded plan-result recovery enabled.'))
    actions.append(Node(package='hb_robot_skills', executable='return_to_inspection_home_server',
                        name='return_to_inspection_home_server', output='screen',
                        parameters=[moveit.to_dict(), clock, {'inspection_home_state': ParameterValue(home, value_type=str)}]))
    return actions


def generate_launch_description():
    bringup = Path(get_package_share_directory('hb_robot_bringup'))
    arguments = [DeclareLaunchArgument('experiment_config',
                 default_value=str(bringup / 'config/experiment.yaml'),
                 description='Central profile experiment configuration.')]
    for name, description in (
        ('get_env_collision_objects', 'Capture robot-filtered LiDAR before inspection'),
        ('inspection_environment_voxel_size_m', 'Pre-profile collision cube/voxel edge in metres'),
        ('workpiece_collision_extension_m', 'Collision extrusion beyond each observed beam end in metres; leaves measurements unchanged'),
        ('scene_base_frame', 'Shared RGB-D and LiDAR frame'),
        ('inspection_home_state', 'SRDF named joint state for inspection home and NBV bounds'),
        ('start_task_state', 'Start TaskState; false when it is already running'),
        ('inspection_udp_only', 'Use UDP instead of shared memory for InspectProfile only'),
        ('use_sim_time', 'Use simulation clock on all experiment nodes'),
    ):
        arguments.append(DeclareLaunchArgument(name, default_value='',
                         description=description + '; empty uses experiment.yaml.'))
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_nodes)])
