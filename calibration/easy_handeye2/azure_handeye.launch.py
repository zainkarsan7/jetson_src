"""Azure eye-in-hand calibration; no dummy TF, camera mount update or motion."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    folder = Path(__file__).resolve().parent
    arg = LaunchConfiguration
    parameters = {
        'name': arg('name'),
        'calibration_type': 'eye_in_hand',
        'robot_base_frame': arg('robot_base_frame'),
        'robot_effector_frame': arg('robot_effector_frame'),
        'tracking_base_frame': arg('camera_frame'),
        'tracking_marker_frame': arg('board_frame'),
    }
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='ur10e_azure_rigid_20261202'),
        DeclareLaunchArgument('start_backend', default_value='true'),
        DeclareLaunchArgument('start_detector', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('robot_base_frame', default_value='ur10e_base_link'),
        DeclareLaunchArgument('robot_effector_frame', default_value='ur10e_tool0'),
        DeclareLaunchArgument('camera_frame', default_value='rgb_camera_link'),
        DeclareLaunchArgument('board_frame', default_value='azure_charuco_board'),
        DeclareLaunchArgument('pose_topic', default_value='/handeye_detector/target_pose'),
        DeclareLaunchArgument('detector_config', default_value=str(folder/'azure_charuco.yaml')),
        GroupAction(condition=IfCondition(arg('start_backend')), actions=[
            # Run the existing package only as the RGB ChArUco detector.
            # Its capture/solve/save services are not invoked by this launch.
            Node(package='handeye_calibration_ros2', executable='calibration_node',
                 name='handeye_detector', output='screen',
                 condition=IfCondition(arg('start_detector')),
                 parameters=[arg('detector_config'), {
                     'base_frame': arg('robot_base_frame'),
                     'effector_frame': arg('robot_effector_frame'),
                     'camera_frame': arg('camera_frame'),
                 }]),
            ExecuteProcess(output='screen', cmd=[
                FindExecutable(name='python3'), str(folder/'board_pose_to_tf.py'),
                '--ros-args', '-p', ['pose_topic:=', arg('pose_topic')],
                '-p', ['camera_frame:=', arg('camera_frame')],
                '-p', ['board_frame:=', arg('board_frame')],
            ]),
            Node(package='easy_handeye2', executable='handeye_server',
                 name='handeye_server', output='screen', parameters=[parameters]),
        ]),
        Node(package='easy_handeye2', executable='rqt_calibrator.py',
             name='handeye_rqt_calibrator', output='screen',
             condition=IfCondition(arg('gui')), parameters=[parameters]),
    ])
