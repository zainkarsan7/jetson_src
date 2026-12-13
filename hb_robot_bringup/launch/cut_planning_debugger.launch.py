"""Only the offline planning harness. No MoveGroup server/controllers/skills/BT."""
from pathlib import Path
import json
import hashlib
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    fixture = Path(value('fixture')).expanduser().resolve()
    manifest = json.loads((fixture / 'manifest.json').read_text())
    for name, expected in manifest.get('files_sha256', {}).items():
        if Path(name).name != name or hashlib.sha256((fixture / name).read_bytes()).hexdigest() != expected:
            raise ValueError('Fixture checksum mismatch: ' + name)
    for name in ('estimate.cdr', 'camera_info.cdr', 'camera_extrinsic.cdr'):
        if not (fixture / name).is_file():
            raise ValueError('Missing fixture file: ' + name)
    config = (MoveItConfigsBuilder('hb_robot', package_name='hb_robot_moveit_config')
              .robot_description(file_path='config/hb_robot.urdf.xacro')
              .robot_description_semantic(file_path='config/hb_robot.srdf')
              .robot_description_kinematics(file_path='config/kinematics.yaml')
              .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
              .to_moveit_configs()).to_dict()
    for name, file in [('robot_description', 'robot.urdf'), ('robot_description_semantic', 'robot.srdf')]:
        if (fixture / file).exists():
            config[name] = (fixture / file).read_text()
    root = Path(get_package_share_directory('hb_robot_skills')) / 'config'
    parameters = yaml.safe_load((root / 'cut_relocalization.yaml').read_text())['cut_profile_server']['ros__parameters']
    measurement = yaml.safe_load((root / 'inspect_cut_measurement.yaml').read_text())['inspect_cut_server']['ros__parameters']
    parameters.update({k: v for k, v in measurement.items() if k.startswith('laser_line.') or k == 'measurement_strategy'})
    parameters.update(yaml.safe_load((root / 'planning_debugger.yaml').read_text())['cut_planning_debugger']['ros__parameters'])
    if value('config'):
        document = yaml.safe_load(Path(value('config')).read_text())
        parameters.update(document['cut_planning_debugger']['ros__parameters'])
    parameters.update(fixture_dir=str(fixture), fixture_scope=manifest['scene_scope'], autorun=value('autorun').lower() == 'true',
                      run_once=value('run_once').lower() == 'true',
                      allow_generated_workpiece=value('allow_generated_workpiece').lower() == 'true')
    return [LogInfo(msg='Offline planning, ROS_DOMAIN_ID=217; fixture scope=' + manifest['scene_scope']),
            Node(package='hb_robot_skills', executable='cut_planning_debugger', name='cut_planning_debugger',
                 output='screen', parameters=[config, parameters])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fixture', description='Immutable scene/estimate/intrinsics fixture directory'),
        DeclareLaunchArgument('config', default_value='', description='Optional debugger parameter overrides'),
        DeclareLaunchArgument('autorun', default_value='false'),
        DeclareLaunchArgument('run_once', default_value='false'),
        DeclareLaunchArgument('allow_generated_workpiece', default_value='false',
                              description='Explicitly permit a historical profile extrusion when scene has no committed workpiece'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '217'),
        OpaqueFunction(function=setup)])
