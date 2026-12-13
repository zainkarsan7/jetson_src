from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import yaml


def _inspection_measurement_parameters(context):
    # Resolve the selected file before constructing the node. Mixing a named
    # YAML scope with wildcard launch dictionaries can make ROS retain the YAML
    # value even when the wildcard override appears in a later parameter file.
    path = Path(LaunchConfiguration("inspect_cut_measurement_config").perform(context))
    with path.open() as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"{path}: expected inspect_cut_server.ros__parameters")
    node = document.get("inspect_cut_server", document.get("/inspect_cut_server"))
    if not isinstance(node, dict) or not isinstance(node.get("ros__parameters"), dict):
        raise ValueError(f"{path}: expected inspect_cut_server.ros__parameters")
    parameters = dict(node["ros__parameters"])
    override = LaunchConfiguration("inspect_cut_measurement_strategy").perform(context).strip()
    strategy = override or parameters.get("measurement_strategy", "laser_line")
    if strategy not in ("rgbd", "laser_line"):
        raise ValueError(f"{path}: measurement_strategy must be rgbd or laser_line, got {strategy!r}")
    parameters["measurement_strategy"] = strategy
    return parameters

def generate_launch_description():
    profile_config = Path(get_package_share_directory("hb_robot_skills")) / "config" / "profile_inspection.yaml"
    with profile_config.open() as stream:
        profile_defaults = yaml.safe_load(stream)["inspect_profile_server"]["ros__parameters"]
    # Preserve the YAML as the default while allowing a per-run mode override.
    relocalization_config = Path(get_package_share_directory("hb_robot_skills")) / "config" / "cut_relocalization.yaml"
    with relocalization_config.open() as stream:
        relocalization_defaults = yaml.safe_load(stream)["cut_profile_server"]["ros__parameters"]
    correction_mode_default = str(relocalization_defaults.get("relocalization.correction_mode", 1))
    registration_strategy_default = str(relocalization_defaults.get("relocalization.registration_strategy", "model_surfaces"))
    moveit_config=  (MoveItConfigsBuilder(
        "hb_robot",
        package_name="hb_robot_moveit_config"
    ).robot_description(file_path="config/hb_robot.urdf.xacro")
    .robot_description_semantic(file_path="config/hb_robot.srdf")
    .robot_description_kinematics(file_path="config/kinematics.yaml")
    .planning_pipelines(pipelines=[
        "ompl","chomp","pilz_industrial_motion_planner",
    ])
    # .sensors_3d(file_path="config/sensors_3d.yaml")
    # Skill monitors consume MoveGroup's authoritative scene. Republishing on
    # /monitored_planning_scene would circulate stale full worlds between them.
    .planning_scene_monitor(
        publish_planning_scene=False,
        publish_geometry_updates=False,
        publish_state_updates=False,
        publish_transforms_updates=False,
    )
    .to_moveit_configs()
    )
    home_parameters = {"inspection_home_state": ParameterValue(
        LaunchConfiguration("inspection_home_state"), value_type=str)}
    # inspect_scene_server= Node(
    #     package= "hb_robot_skills",
    #     executable = "inspect_scene_server",
    #     name = "inspect_scene_server",
    #     output="screen",
    #     # prefix = ["gdb -ex run --args"],
    #     parameters = [moveit_config.robot_description,
    #     moveit_config.robot_description_semantic,
    #     moveit_config.robot_description_kinematics,
    #     {"skip_inspection_motion": False},
    #     ],
    # )

    inspect_profile_server= Node(
        package= "hb_robot_skills",
        executable = "inspect_profile_server",
        name = "inspect_profile_server",
        output="screen",
        additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
            Path(get_package_share_directory("hb_robot_skills")) / "config" / "profile_udp.xml")},
        # prefix = ["gdb -ex run --args"],
        parameters = [moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        profile_defaults, home_parameters,
        {"skip_inspection_motion": False,
        "workpiece_collision_extension_m": ParameterValue(
            LaunchConfiguration("workpiece_collision_extension_m"), value_type=float),
        "get_env_collision_objects": ParameterValue(LaunchConfiguration("get_env_collision_objects"), value_type=bool),
        "platform_imu_topic": LaunchConfiguration("platform_imu_topic"),
        "platform_imu_2_topic": ParameterValue(LaunchConfiguration("platform_imu_2_topic"), value_type=str),
        "require_plan_approval": True,
         },
        ],
    )

    def cut_profile_server(context):
        return [Node(
            package= "hb_robot_skills",
            executable = "cut_profile_server",
            name = "cut_profile_server",
            output="screen",
            ros_arguments=[
            "--log-level",
            "move_group_interface:=warn",
        ],
            # prefix = ["gdb -ex run --args"],
            # parameters = [moveit_config.robot_description,
            # moveit_config.robot_description_semantic,
            # moveit_config.robot_description_kinematics,
            parameters = [moveit_config.to_dict(), home_parameters, _inspection_measurement_parameters(context),
            PathJoinSubstitution([FindPackageShare("hb_robot_skills"), "config", "cut_relocalization.yaml"]),{
            "relocalize_cut": ParameterValue(LaunchConfiguration("relocalize_cut"), value_type=bool),
            "relocalization.correction_mode": ParameterValue(
                LaunchConfiguration("relocalization_correction_mode"), value_type=int),
            "relocalization.registration_strategy": ParameterValue(
                LaunchConfiguration("relocalization_registration_strategy"), value_type=str),
            "flange_lead_in_m": ParameterValue(LaunchConfiguration("flange_lead_in_m"), value_type=float),
            "flange_lead_out_m": ParameterValue(LaunchConfiguration("flange_lead_out_m"), value_type=float),
            "flange_back_cut_enabled": ParameterValue(LaunchConfiguration("flange_back_cut_enabled"), value_type=bool),
            "flange_back_cut_m": ParameterValue(LaunchConfiguration("flange_back_cut_m"), value_type=float),
            "flange_retry_extra_inboard_m": ParameterValue(LaunchConfiguration("flange_retry_extra_inboard_m"), value_type=float),
            "cut_speed_m_s": ParameterValue(LaunchConfiguration("cut_speed_m_s"), value_type=float),
            "web_cut_speed_m_s": ParameterValue(LaunchConfiguration("web_cut_speed_m_s"), value_type=float),
            "skip_cutting_motion": False,
            "enable_cutting_process": True,
            "kerf_process_recording": ParameterValue(LaunchConfiguration("kerf_identification"), value_type=bool),
            "height.enable_voltage_tracking": True,
            "height.status_timeout_ms": 750,
            "height.prepare_timeout_ms": 5000,
            "height.search_timeout_ms": 8000,
            "height.home_timeout_ms": 20000,
            "height.pierce_dwell_ms": 0,
            "require_plan_approval": True,
            "transit.velocity_scaling": 0.1,
            "transit.acceleration_scaling": 0.01,
            "cut_planning.mode": ParameterValue(
        LaunchConfiguration("cut_planning_mode"),
        value_type=str),
            "cut_transit.return_home_between_cuts": True, # ParameterValue(LaunchConfiguration("return_home_between_cuts"), value_type=bool),
            "cut_transit.return_home_after_last_cut": True, #ParameterValue(LaunchConfiguration("return_home_after_last_cut"), value_type=bool),
            "cut_geometry.max_pose_samples": 64,
            "cut_geometry.feasible_samples": 8,
            "cut_geometry.refinement_iterations": 8,
            "cut_geometry.ik_timeout_s": 0.05,
            "cut_geometry.waypoint_beam_width": 3,
            "cut_geometry.explore_ik_branches": True,
            "cut_sampling.max_candidates_per_roll": 3,
            "cut_geometry.direction_seed_states": ["cut_forward", "cut_down", "cut_up"],
            "cut_geometry.direction_seed_pose_samples": 12,
            # Geometric seed + reference seed + bounded local perturbations;
            # only the final two attempts per roll explore globally.
            "cut_sampling.roll_samples": 8,
            "cut_sampling.seeds_per_roll": 12,
            "cut_sampling.global_seeds_per_roll": 3,
            "cut_sampling.local_seed_radius_rad": 0.35,
            "cut_sampling.local_ik_consistency_rad": 0.75,
            "cut_sampling.max_candidates": 32,
            "cut_cost.transit_weight": 3.0,
            "cut_cost.process_weight": 1.0,
            "cut_cost.preferred_joint_travel_rad": 1.0,
            "cut_cost.excess_travel_weight": 8.0,
            # Optional hard limit on accumulated travel of any joint per transit.
            # Zero keeps large but necessary transits available at a higher cost.
            "cut_cost.max_transit_joint_travel_rad": 0.0,
            },]
            ,
        )]
    def inspect_cut_server(context):
        measurement = _inspection_measurement_parameters(context)
        return [
            LogInfo(msg=["Kerf inspection measurement_strategy=", measurement["measurement_strategy"],
                         "; config=", LaunchConfiguration("inspect_cut_measurement_config"),
                         "; source=", "launch override" if
                         LaunchConfiguration("inspect_cut_measurement_strategy").perform(context).strip()
                         else "measurement YAML"]),
            Node(package="hb_robot_skills", executable="inspect_cut_server", name="inspect_cut_server", output="screen",
             parameters=[moveit_config.to_dict(), str(relocalization_config), measurement, home_parameters,
                 {k: v for k, v in relocalization_defaults.items() if k.startswith("transit.")}, {
                 "preview_only": ParameterValue(LaunchConfiguration("inspect_cut_preview_only"), value_type=bool),
                 "require_plan_approval": True,
                 "skip_inspection_motion": False,
                 "enable_geometric_kerf_evidence": True,
                 "flange_lead_in_m": ParameterValue(LaunchConfiguration("flange_lead_in_m"),value_type=float),
                 "flange_retry_extra_inboard_m": ParameterValue(LaunchConfiguration("flange_retry_extra_inboard_m"),value_type=float),
                 "kerf_support_policy": ParameterValue(LaunchConfiguration("kerf_identification"),value_type=bool),
                 "kerf_diagnostics": ParameterValue(LaunchConfiguration("kerf_diagnostics"),value_type=bool),
                 "kerf_diagnostics_verbosity": ParameterValue(LaunchConfiguration("kerf_diagnostics_verbosity"),value_type=int),

                 
                 }]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument("flange_lead_in_m", default_value="0.008", description="Flanges only: initial inboard ignition offset in metres; 0 disables entry sequence"),
        DeclareLaunchArgument("flange_lead_out_m", default_value="0.003", description="Flange outer endpoint only: checked cutting tail then torch-OFF return to saved retract start; 0 disables"),
        DeclareLaunchArgument("flange_back_cut_enabled", default_value="true", description="Back-cut after the first flange pierce; retry is always forward-only"),
        DeclareLaunchArgument("flange_back_cut_m", default_value="0.008", description="Initial back-cut distance, capped at the planned edge; 0 disables back-cut"),
        DeclareLaunchArgument("flange_retry_extra_inboard_m", default_value="0.001", description="One forward-only re-entry after back-cut arc loss, this far beyond first entry; 0 disables retry; no intervening inspection"),
        DeclareLaunchArgument("cut_speed_m_s", default_value="0.008",
            description="Flange/default cut TCP speed in metres/second (0.008 = 8 mm/s). Retained by new plans and recuts; webs use web_cut_speed_m_s."),
        DeclareLaunchArgument("web_cut_speed_m_s", default_value="0.015",
            description="Web-only cut TCP speed in metres/second (0.015 = 15 mm/s). Retained by new plans, relocalization and recuts. Restart skills to change."),
        DeclareLaunchArgument("inspection_home_state", default_value="inspection_haulotte",
            description="SRDF named joint state for global inspection home, NBV home bounds and home transits. Restart skills after changing."),
        DeclareLaunchArgument("get_env_collision_objects",
            default_value=str(profile_defaults.get("get_env_collision_objects", False)).lower(),
            description="Capture robot-filtered LiDAR collision objects before InspectProfile; no workpiece exclusion. Default off."),
        DeclareLaunchArgument("workpiece_collision_extension_m",
            default_value=str(profile_defaults.get("workpiece_collision_extension_m", 0.02)),
            description="Collision extrusion beyond EACH observed beam end, in metres along member Z. Leaves measured cloud and cut endpoints unchanged; applies after a new profile inspection."),
        DeclareLaunchArgument("inspection_environment_voxel_size_m", default_value="0.02",
            description="Pre-profile LiDAR voxel edge in metres; also the full collision cube size."),
        DeclareLaunchArgument("relocalization_correction_mode", default_value=correction_mode_default,
            choices=["0", "1", "2"],
            description="Local correction: 0=depth only, 1=XYZ translation with fixed rotation, 2=full pose. Defaults to cut_relocalization.yaml."),
        DeclareLaunchArgument("relocalization_registration_strategy", default_value=registration_strategy_default,
            choices=["reference_projected", "model_surfaces"],
            description="Registration source/objective, independent of correction_mode; model_surfaces uses ideal geometry and visible adjoining faces."),
        DeclareLaunchArgument("relocalize_cut", default_value="true",
            description="Measure and adapt each independent cut at its shared inspection station; set the same argument on hb_robot_bt.launch.xml."),
        DeclareLaunchArgument(
            "cut_planning_mode",
            default_value="independent",
            description="Cut planning mode: monolithic or independent."),
        DeclareLaunchArgument("return_home_between_cuts", default_value="false",
            description="Force home between cuts; false compares direct and home routes by planned travel cost."),
        DeclareLaunchArgument("return_home_after_last_cut", default_value="true",
            description="Return to inspection_home_state after the final retract."),
        DeclareLaunchArgument("inspect_cut_preview_only", default_value="false",
            description="Preview inspection views; false permits post-cut camera motion."),
        DeclareLaunchArgument("inspect_cut_measurement_strategy", default_value="", choices=["", "rgbd", "laser_line"],
            description="Empty uses measurement_strategy from the selected measurement YAML (shipped default: laser_line); rgbd/laser_line explicitly overrides it."),
        DeclareLaunchArgument("inspect_cut_measurement_config",
            default_value=str(Path(get_package_share_directory("hb_robot_skills"))/"config"/"inspect_cut_measurement.yaml")),
        DeclareLaunchArgument("kerf_identification", default_value="true",
            description="Run passive RGB-D/process kerf identification; does not verify cut-through."),
        DeclareLaunchArgument("kerf_diagnostics", default_value="true",
            description="Publish bounded kerf bin/ray/pixel diagnostics and write per-inspection TSV traces."),
        DeclareLaunchArgument("kerf_diagnostics_verbosity", default_value="1",
            description="0: files/topics only, 1: summaries, 2: bin tables, 3: every stencil ray in rosout."),
        DeclareLaunchArgument("platform_imu_2_topic", default_value="/mpu6050_2/imu",
            description="Additional platform accelerometer. Set empty for lidar-only operation."),
        DeclareLaunchArgument("platform_imu_topic", default_value="/mpu6050/imu",
            description="Independent platform-fixed IMU; never use robot-mounted /k4a/imu here."),
        # Lidar IMU noise is higher than camera-settling noise. This initial
        # platform-only allowance matches platform_telemetry's existing default;
        # validate it against stationary AND disturbed recordings before cutting.
        DeclareLaunchArgument("platform_imu_max_accel_rms", default_value="0.2",
            description="Platform acceleration vector RMS about the window mean, in m/s^2; startup calibration setting."),
        Node(package="hb_robot_skills", executable="task_state_server", output="screen",
             parameters=[{"platform_imu_topic": "/mpu6050/imu",
                            "platform_imu_2_topic": "/mpu6050_2/imu",
                            "platform_imu.mpu6050_gyro_bias": [
                                                                -0.0787,
                                                                0.0088,
                                                                -0.0031,
                                                            ],
                            "platform_imu.mpu6050_2_gyro_bias": [
                                -0.0787,
                                0.0088,
                                -0.0031,
                            ],
                            "platform_imu.max_gyro_rms": 10.01,
                            "platform_imu.max_accel_rms":10.15,
                            "platform_imu.max_mean_gyro": 10.03,

                            "platform_imu.confidence_window_s": 2.0,
                            "platform_imu.confidence_acquire": 0.90,
                            "platform_imu.confidence_release": 0.65,
                            "platform_imu.supervision_grace_s": 0.80,

                            "platform_imu.hard_peak_gyro_rad_s": 10.20,
                            "platform_imu.hard_peak_accel_m_s2": 10.80,
                        }]),

        Node(
                package="hb_robot_perception",
                executable="capture_cut_environment_node",
                output="screen",
                parameters=[{
                    "jacket_padding_m": 0.075,
                    "workpiece_margin_m": 0.3,
                    "voxel_size_m": 0.05,
                    "inspection_voxel_size_m": ParameterValue(LaunchConfiguration("inspection_environment_voxel_size_m"), value_type=float),
                    "min_voxel_scans": 3,
                    "capture_duration_s": 4.0,
                    "debug_allow_invalid_scene": True,
                    "debug_publish_only": False,
                    "publish_debug_markers": True,
                    "max_state_age_s": 1.0,
                    "lidar_max_range_m": 3.0,
                    "scan_lenience": 10,
                    "robot_description_node": "/robot_state_publisher",
                }],
            ),


        Node(package="hb_robot_skills", executable="revalidate_workpiece_server", output="screen"),
        OpaqueFunction(function=inspect_cut_server),
        Node(package="hb_robot_skills", executable="return_to_inspection_home_server",
             output="screen", parameters=[moveit_config.to_dict(), home_parameters]),
        OpaqueFunction(function=cut_profile_server),
        inspect_profile_server
    ])



