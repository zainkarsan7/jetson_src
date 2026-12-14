#include "hb_robot_skills/inspection_home.hpp"
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include "hb_robot_skills/kerf_diagnostics.hpp"
#include "hb_robot_skills/local_cut_scene.hpp"
#include "hb_robot_skills/local_cut_capture.hpp"
#include "hb_robot_skills/inspection_station_view.hpp"
#include "hb_robot_skills/laser_line_inspection.hpp"
#include "hb_robot_skills/inspection_laser_route.hpp"
#include "hb_robot_skills/cut_transit_parameters.hpp"
#include "hb_robot_perception/rgbd_projection.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/stored_route_endpoints.hpp"
#include "hb_robot_skills/private_scene_planner.hpp"
#include "hb_robot_skills/scheduling_diagnostics.hpp"
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"
#include "hb_robot_skills/motion/cut_inspection.hpp"
#include "hb_robot_skills/kerf_observation.hpp"
#include "hb_robot_skills/kerf_evidence.hpp"
#include "hb_robot_skills/motion/cut_candidate_graph.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/named_cut_posture.hpp"
#include "hb_robot_skills/motion/inspection_sweep_order.hpp"
#include "hb_robot_skills/motion/cut_inspection_seed_cache.hpp"
#include "hb_robot_interfaces/action/inspect_cut.hpp"
#include "hb_robot_interfaces/msg/kerf_observation.hpp"
#include "hb_robot_interfaces/msg/cut_axis_trajectory.hpp"
#include "hb_robot_skills/kerf_axis_trajectory.hpp"
#include <deque>
#include <hb_robot_interfaces/msg/kerf_identification.hpp>
#include "hb_robot_skills/kerf_support_join.hpp"
#include "hb_robot_skills/inspection_action_result.hpp"
#include "hb_robot_skills/kerf_inprocess.hpp"
#include "hb_robot_skills/inspection_output_queue.hpp"
#include "hb_robot_interfaces/msg/kerf_ray_sample.hpp"
#include "hb_robot_interfaces/srv/evaluate_kerf.hpp"
#include "hb_robot_interfaces/srv/approve_motion.hpp"
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <condition_variable>
#include <type_traits>
#include "hb_robot_interfaces/srv/get_cut_definition.hpp"
#include "hb_robot_interfaces/srv/replay_kerf.hpp"
#include <iomanip>
#include <sstream>
#include "hb_robot_perception/profile_library.hpp"
#include "hb_robot_perception/cropped_rgbd_acquisition.hpp"
#include "hb_robot_perception/perception_types.hpp"
#include "hb_robot_skills/platform_supervision_client.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/pose_array.hpp>
#include <atomic>
#include <thread>
#include <map>
#include <limits>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hb_robot_skills {
class InspectCutServer : public rclcpp::Node {
  using Action = hb_robot_interfaces::action::InspectCut;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;
  using Plan = MoveGroup::Plan;

public:
  InspectCutServer() : Node("inspect_cut_server") {
    group_ = declare_parameter<std::string>("planning_group", "manipulator");
    inspection_home_state_ = inspectionHomeParameter(*this);
    // IK link in the robot model. The calibrated optical frame comes from RGB-D.
    camera_ = declare_parameter<std::string>("camera_link", "camera_visor");
    frame_ = declare_parameter<std::string>("scene_base_frame", "world");
    measurement_strategy_=declare_parameter<std::string>("measurement_strategy","rgbd");
    if(measurement_strategy_!="rgbd"&&measurement_strategy_!="laser_line")
      throw std::invalid_argument("measurement_strategy must be rgbd or laser_line");
    laser_config_.topic=declare_parameter<std::string>("laser_line.topic","/baumer/measurement");
    laser_config_.sensor_frame=declare_parameter<std::string>("laser_line.sensor_frame","baumer_link");
    laser_mount_calibrated_=declare_parameter<bool>("laser_line.mount_calibrated",false);
    laser_config_.standoff=positive("laser_line.standoff_m",.22);
    laser_config_.transit_velocity=positive("laser_line.transit_velocity_scaling",.05);
    laser_config_.transit_acceleration=positive("laser_line.transit_acceleration_scaling",.01);
    laser_config_.standoff_search_radius=declare_parameter<double>("laser_line.standoff_search_radius_m",0.);
    laser_config_.speed=positive("laser_line.speed_m_s",.005);
    laser_config_.step=positive("laser_line.cartesian_step_m",.002);
    laser_config_.joint_step=positive("laser_line.max_joint_step_rad",.15);
    laser_config_.station_delta=positive("laser_line.max_station_joint_delta_rad",1.);
    laser_config_.in_plane_offset=declare_parameter<double>("laser_line.in_plane_search_radius_m",.01);
    laser_config_.ik_timeout=positive("laser_line.ik_timeout_s",.03);
    laser_config_.cells=boundedCount("laser_line.samples_per_bin",3,32);
    laser_config_.min_readings=boundedCount("laser_line.min_readings_per_cell",1,100);
    laser_measurement_passes_=boundedCount("laser_line.max_measurement_passes",2,3);
    laser_config_.cross_track=positive("laser_line.max_cross_track_m",.005);
    laser_config_.standoff_tolerance=positive("laser_line.standoff_tolerance_m",.005);
    laser_config_.axis_angle=positive("laser_line.max_axis_angle_rad",.08726646259971647);
    laser_config_.latency=declare_parameter<double>("laser_line.sensor_latency_bound_s",.05);
    laser_config_.uncertainty=positive("laser_line.max_position_uncertainty_m",.001);
    laser_config_.max_duration=positive("laser_line.max_sweep_duration_s",60.);
    laser_config_.validate();
    laser_route_sub_=create_subscription<hb_robot_interfaces::msg::InspectionLaserRoute>(
        "/cut_profile/inspection_laser_route",rclcpp::QoS(16).reliable().transient_local(),
        [this](hb_robot_interfaces::msg::InspectionLaserRoute::ConstSharedPtr msg) {
          if(msg->context_id.empty()||msg->legs.size()!=3||msg->starts.size()!=3) return;
          std::lock_guard<std::mutex> lock(laser_route_mutex_);
          laser_routes_.erase(std::remove_if(laser_routes_.begin(),laser_routes_.end(),
              [&](const auto& old){return old->context_id==msg->context_id;}),laser_routes_.end());
          laser_routes_.push_back(msg);if(laser_routes_.size()>16) laser_routes_.pop_front();
        });
    infer_evidence_ = declare_parameter<bool>("enable_geometric_kerf_evidence", false);
    ray_config_.allow_sampled_open_verdict =
        declare_parameter<bool>("allow_sampled_open_verdict", false);
    ray_config_.depth_uncertainty = positive("kerf_depth_uncertainty", 0.002);
    ray_config_.half_kerf_width = positive("kerf_half_width", 0.001);
    ray_config_.bin_width = positive("kerf_bin_width", 0.002);
    center_only_ = declare_parameter<bool>("center_view_only", true);
    if(!center_only_) RCLCPP_WARN(get_logger(),"[KERF CONFIG] center_view_only=false retired: one frontal RGB-D station per feature; laser_line adds the measured traverse");
    center_only_=true;
    min_capture_frames_ = boundedCount("min_capture_frames", 8, 100);
    min_feature_points_ = boundedCount("min_feature_points", 2000, 1000000);
    depth_pixel_stride_ = boundedCount("depth_profile_pixel_stride", 2, 16);
    // Compatibility with older launch files: these no longer gate acquisition.
    const auto overrides = get_node_parameters_interface()->get_parameter_overrides();
    for (const auto* retired : {"max_capture_frames", "station_capture_timeout_s", "task_state_timeout_ms"})
      if (overrides.count(retired))
        RCLCPP_WARN(get_logger(), "[KERF CONFIG] Ignoring retired parameter '%s': acquisition waits for integrations; motion uses platform supervision", retired);
    spacing_ = positive("sample_spacing", 0.025);
    standoff_ = positive("camera_standoff", 0.30);
    band_ = positive("kerf_half_band", 0.015);
    margin_ = positive("profile_margin", 0.02);
    range_ = positive("depth_range", 1.0);
    timeout_ = positive("acquisition_timeout", 5.0);
    stability_timeout_ = positive("stability_timeout", 10.0);
    rgbd_topic_ = declare_parameter<std::string>("perception_rgbd_topic", "/k4a/rgbd");
    view_request_.pos_tol = positive("view_position_tolerance_m", 0.12);
    view_request_.roll_tol = positive("view_roll_tolerance_rad", 3.141592653589793);
    view_request_.optical_station_sampling = true;
    view_policy_.max_angle_rad = positive("view_front_angle_rad", 0.2617993877991494);
    view_policy_.max_range_m = range_;
    if(view_request_.pos_tol>0.15 || view_request_.roll_tol>M_PI || view_policy_.max_angle_rad>0.52)
      throw std::invalid_argument("Invalid bounded inspection view policy");
    view_request_.ik_timeout = positive("view_ik_timeout_s", 0.02);
    view_request_.joint_delta = positive("view_joint_consistency_rad", 6.28);
    view_request_.num_candidates = boundedCount("view_samples", 48, 256);
    max_view_solutions_ = boundedCount("view_solutions", 6, 16);
    seed_trials_ = boundedCount("view_seed_trials", 16, 64);
    local_seed_radius_ = positive("view_local_seed_radius_rad", 0.35);
    local_consistency_ = positive("view_local_ik_consistency_rad", 0.75);
    station_joint_step_ = positive("view_station_joint_step_rad", 0.35);
    cut_station_radius_ = positive("view_cut_joint_radius_rad", 1.0);
    const double excess_travel = positive("inspection_max_excess_joint_travel_rad", 3.141592653589793);
    transit_options_=cutTransitSearchParameters(*this);
    transit_options_.validate=[this,excess_travel](const Plan& plan) {
      const double excess=motion::maximumExcessJointTravel(plan.trajectory_);
      if(excess<=excess_travel) return true;
      RCLCPP_WARN(get_logger(),"[KERF TRANSIT REJECT] predicate=excess_joint_travel excess_rad=%.3f limit_rad=%.3f; trying another route",
          excess,excess_travel);
      return false;
    };
    direction_seed_names_ = declare_parameter<std::vector<std::string>>(
      "cut_geometry.direction_seed_states", {"cut_forward", "cut_down", "cut_up"});
    planning_timeout_ = positive("inspection_planning_timeout_s", 120.0);
    transit_budget_ = positive("inspection_transit_budget_s", 15.0);    
    local_transit_budget_ = positive("inspection_station_ptp_budget_s", 2.0);
    transit_options_.guided_ptp_time_s = positive("inspection_ptp_call_timeout_s", 2.0);
    transit_options_.guide_link = camera_;

    planning_time_ = positive("planning_time", 5.0);
    transit_options_.velocity_scaling = positive("transit.velocity_scaling", 0.05);
    transit_options_.acceleration_scaling = positive("transit.acceleration_scaling", 0.01);
    if (transit_options_.velocity_scaling > 1.0 || transit_options_.acceleration_scaling > 1.0)
      throw std::invalid_argument("Transit scaling must be in (0, 1]");
    require_plan_approval_ = declare_parameter<bool>("require_plan_approval", true);
    skip_motion_ = declare_parameter<bool>("skip_inspection_motion", true);
    // Preview is deliberately separate from successful acquisition.
    preview_ = declare_parameter<bool>("preview_only", true);
    declare_parameter<std::string>("perception_rgb_topic", "/k4a/rgb/image_raw");
    declare_parameter<std::string>("perception_depth_topic", "/k4a/depth_to_rgb/image_raw");
    declare_parameter<std::string>("perception_camera_info_topic", "/k4a/depth_to_rgb/camera_info");
  }
  ~InspectCutServer() override {
    shutting_down_.store(true);
    interrupt("server shutdown");
    if (worker_.joinable())
      worker_.join();
    laser_receiver_.reset();
    if (supervision_receiver_) supervision_receiver_->stop();
    if (process_receiver_) process_receiver_->stop();
    process_receiver_.reset();
    inference_.reset();
    diagnostic_output_.reset();
    platform_timer_.reset();
    stability_.reset();
    supervision_receiver_.reset();
    stop_worker_exit_.store(true);
    stop_cv_.notify_all();
    if (stop_worker_.joinable()) stop_worker_.join();
    rgbd_acquisition_.reset(); // Join receiver before destroying its TF buffer.
  }
  void initialize() {
    move_ = std::make_unique<MoveGroup>(shared_from_this(), group_);
    validateInspectionHome(move_->getRobotModel(), group_, inspection_home_state_);
    move_->setPlanningTime(planning_time_);
    move_->setPoseReferenceFrame(frame_);
    move_->setMaxVelocityScalingFactor(transit_options_.velocity_scaling);
    move_->setMaxAccelerationScalingFactor(transit_options_.acceleration_scaling);
    move_->setGoalPositionTolerance(0.002);
    move_->setGoalOrientationTolerance(0.02);
    if (move_->getPlanningFrame() != frame_ || !move_->getRobotModel()->hasLinkModel(camera_))
      throw std::runtime_error("Planning frame mismatch or camera IK link absent from robot model");
    scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
        shared_from_this(), "robot_description");
    if (!scene_monitor_->getPlanningScene())
      throw std::runtime_error("Planning scene unavailable");
    scene_monitor_->startSceneMonitor("/monitored_planning_scene");

    scene_monitor_->startWorldGeometryMonitor();

    scene_monitor_->startStateMonitor();
    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock(),tf2::durationFromSec(measurement_strategy_=="laser_line"?120.:10.));
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    laser_sample_pub_=create_publisher<hb_robot_interfaces::msg::KerfLaserSample>("~/laser_samples",rclcpp::QoS(100).best_effort());
    laser_profile_pub_=create_publisher<hb_robot_interfaces::msg::KerfLaserProfile>("~/laser_profile",rclcpp::QoS(10).reliable().transient_local());
    laser_markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>(
        "~/laser_planning_markers",rclcpp::QoS(1).reliable().transient_local());
    if(measurement_strategy_=="laser_line") {
      if(!laser_mount_calibrated_)
        throw std::runtime_error("laser_line mount is uncalibrated: replace the provisional Baumer pose/housing and set laser_line.mount_calibrated=true");
      const auto* sensor=move_->getRobotModel()->getLinkModel(laser_config_.sensor_frame);
      if(!sensor||rigidAssembly(sensor)!=rigidAssembly(move_->getRobotModel()->getLinkModel(camera_)))
        throw std::runtime_error("laser_line requires sensor_frame in URDF fixed to the camera/tool assembly; no guessed mounting transform");
      laser_receiver_=std::make_unique<LaserLineReceiver>(*this,laser_config_);
    }
    RCLCPP_INFO(get_logger(),"[KERF STRATEGY] strategy=%s frontal_station=required laser_standoff_mm=%.1f samples_per_bin=%zu; gap evidence does not verify separation",
        measurement_strategy_.c_str(),laser_config_.standoff*1000,laser_config_.cells);
    rgbd_acquisition_ = std::make_unique<hb_perception::CroppedRGBDAcquisition>(
        this, tf_.get(), frame_, hb_perception::CroppedRGBDAcquisition::Mode::CaptureWindow,
        rgbd_topic_);
    RCLCPP_INFO(get_logger(),
                "[KERF RGBD] persistent receiver topic=%s; embedded CameraInfo; "
                "roll_reference=%s optical",
                rgbd_topic_.c_str(), inspection_home_state_.c_str());
    supervision_receiver_ = std::make_unique<IsolatedCallbackNode>(*this, "_supervision");
    auto& supervision_node = supervision_receiver_->node();
    supervision_callbacks_ = supervision_node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    stability_ = std::make_unique<hb_robot_skills::PlatformSupervisionClient>(
        supervision_node, std::chrono::milliseconds(750), supervision_callbacks_);
    // STOP may block in MoveIt. Never call it on the heartbeat executor.
    stop_worker_ = std::thread([this] {
      while (!stop_worker_exit_.load()) {
        std::unique_lock<std::mutex> wait(stop_wait_mutex_);
        stop_cv_.wait_for(wait, std::chrono::milliseconds(50), [this] {
          return stop_pending_.load() || stop_worker_exit_.load();
        });
        if (stop_worker_exit_.load()) break;
        stop_pending_.store(false);
        wait.unlock();
        // Also retry on the 50 ms wakeup while interrupted execution is still
        // outstanding. A slow diagnostic publication cannot delay this retry.
        performInterruptedStop();
      }
    });

    display_traj_pub_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "/display_planned_path", rclcpp::QoS(1).reliable().transient_local());
    route_traj_pub_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "~/display_planned_path", rclcpp::QoS(1).reliable().transient_local());
    // InspectProfile remains the sole owner of approve_profile_motion.
    // Use the same service type and GUI pattern with an unambiguous endpoint.
    approval_service_ = create_service<hb_robot_interfaces::srv::ApproveMotion>(
        "approve_inspect_cut_motion",
        [this](hb_robot_interfaces::srv::ApproveMotion::Request::SharedPtr request,
               hb_robot_interfaces::srv::ApproveMotion::Response::SharedPtr response) {
          const bool live = inspectionValid() && stability_->stable();
          std::string message;
          {
            std::lock_guard<std::mutex> lock(approval_mutex_);
            response->accepted = live && approval_pending_ && !approval_decided_;
            if (response->accepted) {
              approval_decided_ = true;
              motion_approved_ = request->approve;
              message = std::string(request->approve ? "Approved: " : "Rejected: ") + approval_description_;
            } else {
              message = "No undecided, live kerf inspection motion awaiting approval";
            }
          }
          setApprovalMessage(*response, response->accepted, message);
          RCLCPP_INFO(get_logger(), "[KERF APPROVAL] %s", message.c_str());
          approval_cv_.notify_all();
        });
    RCLCPP_INFO(get_logger(),
        "[KERF MOTION CONFIG] planner=profile_transit_portfolio velocity=%.3f acceleration=%.3f "
        "approval=%d skip_motion=%d service=%s route_preview=%s",
        transit_options_.velocity_scaling, transit_options_.acceleration_scaling,
        int(require_plan_approval_), int(skip_motion_), approval_service_->get_service_name(),
        route_traj_pub_->get_topic_name());

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/kerf_cloud",
                                                                 rclcpp::QoS(1).transient_local());
    poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("~/viewpoints",
                                                                 rclcpp::QoS(1).transient_local());
    link_poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
        "~/camera_link_viewpoints", rclcpp::QoS(1).transient_local());
    diagnostic_output_=std::make_unique<InspectionOutputQueue>(get_logger());
    observation_pub_ =
        create_publisher<hb_robot_interfaces::msg::KerfObservation>("~/observations", 10);
    depth_profile_pub_ = create_publisher<hb_robot_interfaces::msg::KerfDepthProfile>(
        "~/depth_profile", rclcpp::QoS(5).best_effort());
    rays_pub_ = create_publisher<hb_robot_interfaces::msg::KerfRaySample>(
        "~/ray_samples", rclcpp::QoS(100).best_effort());
    kerf_support_policy_=declare_parameter<bool>("kerf_support_policy",true);
    support_wait_s_=declare_parameter<double>("kerf_support_result_wait_s",30.);
    if(!std::isfinite(support_wait_s_) || support_wait_s_<0 || support_wait_s_>120.)
      throw std::invalid_argument("kerf_support_result_wait_s outside 0..120");
    return_station_for_recut_=declare_parameter<bool>("return_station_for_recut",true);
    if(kerf_support_policy_) {
      inference_=std::make_unique<KerfInProcess>(*this);
      process_receiver_=std::make_unique<IsolatedCallbackNode>(*this,"_kerf_process_receiver");
      process_sub_=process_receiver_->node().create_subscription<hb_robot_interfaces::msg::KerfProcessHistory>(
          "/cut_profile/kerf_process_history",rclcpp::QoS(16).best_effort().transient_local(),
          [this](hb_robot_interfaces::msg::KerfProcessHistory::ConstSharedPtr message){inference_->history(message);});
      process_receiver_->start();
    }
    diagnostics_=std::make_unique<KerfDiagnostics>(*this,frame_,ray_config_);
    axis_trajectory_sub_=create_subscription<hb_robot_interfaces::msg::CutAxisTrajectory>(
        "/cut_profile/axis_trajectory",rclcpp::QoS(16).best_effort().transient_local(),
        [this](hb_robot_interfaces::msg::CutAxisTrajectory::ConstSharedPtr path) {
          if(path->plan_id.empty() || path->feature_id.empty() || path->trajectory.joint_trajectory.points.size()>20000) return;
          std::lock_guard<std::mutex> lock(seed_mutex_);
          axis_paths_.push_back(path);while(axis_paths_.size()>32) axis_paths_.pop_front();
        });
      cut_seeds_sub_ = create_subscription<hb_robot_interfaces::msg::CutInspectionSeeds>(
      "/cut_profile/inspection_seeds", rclcpp::QoS(1).reliable().transient_local(),
      [this](hb_robot_interfaces::msg::CutInspectionSeeds::ConstSharedPtr seeds) {
        if (seeds->features.size()!=seeds->states.size() || seeds->states.size()>4096) return;
        std::lock_guard<std::mutex> lock(seed_mutex_);
        cut_seeds_ = seeds;
      });
    using Evaluate = hb_robot_interfaces::srv::EvaluateKerf;
    using Replay = hb_robot_interfaces::srv::ReplayKerf;
    replay_service_ = create_service<Replay>(
        "~/replay_observation",
        [this](Replay::Request::SharedPtr request, Replay::Response::SharedPtr response) {
          if (busy_) {
            response->message = "Live inspection is active";
            return;
          }
          try {
            const auto model = hb_perception::ProfileLibrary::find(request->profile_name);
            const auto &record = request->observation;
            if (!model || record.cut_id.empty() || record.feature_name.empty())
              throw std::invalid_argument("Missing replay identity");
            auto evidence = request->prior.required_segments.empty()
                                ? initializeEvidence(*model, {record.feature_name}, ray_config_)
                                : request->prior;
            if (!request->prior.required_segments.empty() &&
                (evidence.required_segments != std::vector<std::string>{record.feature_name} ||
                 evidence.cut_id != record.cut_id ||
                 evidence.geometry_version != record.geometry_version ||
                 evidence.pose_version != record.pose_version ||
                 evidence.execution_version != record.execution_version ||
                 evidence.local_context_id != record.local_context.context_id))
              throw std::invalid_argument("Mixed replay feature or epoch");
            hb_perception::Observation ob;
            ob.rgb = std::make_shared<sensor_msgs::msg::Image>(record.rgb);
            ob.depth_to_rgb = std::make_shared<sensor_msgs::msg::Image>(record.depth);
            ob.rgb_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>(record.camera_info);
            ob.camera_pose = record.camera_pose;
            ob.stamp = rclcpp::Time(record.header.stamp);
            if (record.header.frame_id != record.camera_pose.header.frame_id ||
                record.camera_pose.child_frame_id != record.camera_info.header.frame_id ||
                std::abs((rclcpp::Time(record.rgb.header.stamp) -
                          rclcpp::Time(record.depth.header.stamp))
                             .seconds()) > 0.03)
              throw std::invalid_argument("Replay frames or RGB-D timestamps disagree");
            (void)kerfObservationCloud(
                ob, range_); // Validate encoding, dimensions, intrinsics and buffers.
            Eigen::Isometry3d world_from_cut;
            tf2::fromMsg(record.cut_pose, world_from_cut);
            const auto camera = tf2::transformToEigen(record.camera_pose);
            if (!world_from_cut.matrix().allFinite() || !camera.matrix().allFinite() ||
                !world_from_cut.linear().transpose().isApprox(world_from_cut.linear().inverse(),
                                                              1e-4) ||
                !camera.linear().transpose().isApprox(camera.linear().inverse(), 1e-4))
              throw std::invalid_argument("Invalid replay transforms");
            accumulateKerfEvidence(evidence, *model, ob, world_from_cut, ray_config_);
            evidence.header = record.header;
            evidence.cut_id = record.cut_id;
            evidence.geometry_version = record.geometry_version;
            evidence.pose_version = record.pose_version;
            evidence.execution_version = record.execution_version;
            evidence.local_context_id = record.local_context.context_id;
            evidence.registration_valid = true;
            response->evidence = std::move(evidence);
            response->success = true;
            response->message = "Offline TF-registered inference only";
          } catch (const std::exception &e) {
            response->message = e.what();
          }
        });
    using Definition = hb_robot_interfaces::srv::GetCutDefinition;
    definition_service_ = create_service<Definition>(
        "~/cut_definition",
        [](Definition::Request::SharedPtr request, Definition::Response::SharedPtr response) {
          const auto model = hb_perception::ProfileLibrary::find(request->profile_name);
          if (!model)
            return;
          std::ostringstream out;
          out << std::setprecision(9) << model->name << ' ' << model->height << ' ' << model->width;
          for (const auto &f : model->cut_features)
            out << "\nfeature " << f.name << ' ' << int(f.type) << ' ' << f.start.x() << ' '
                << f.start.y() << ' ' << f.end.x() << ' ' << f.end.y() << ' '
                << f.outward_normal.x() << ' ' << f.outward_normal.y();
          for (const auto &primitive : model->boundary) {
            if (const auto *line = std::get_if<hb_perception::LineSegment2D>(&primitive))
              out << "\nline " << line->a.x() << ' ' << line->a.y() << ' ' << line->b.x() << ' '
                  << line->b.y();
            else {
              const auto &arc = std::get<hb_perception::ArcSegment2D>(primitive);
              out << "\narc " << arc.center.x() << ' ' << arc.center.y() << ' ' << arc.start << ' '
                  << arc.end << ' ' << arc.radius;
            }
          }
          response->found = true;
          response->definition = out.str();
        });
    evaluate_service_ =
        create_service<Evaluate>("~/evaluate_evidence", [this](Evaluate::Request::SharedPtr request,
                                                           Evaluate::Response::SharedPtr response) {
          const auto verdict = hb_robot::recovery::evaluateFeature(
              request->evidence, request->state, request->cut_id, request->feature_id,
              request->last_motion_epoch);
          response->status = verdict.status;
          response->residuals = verdict.residuals;
          RCLCPP_INFO(get_logger(),"[KERF EVALUATE] cut=%s feature=%s status=%u reason=%s residual_bins=%zu",
              request->cut_id.c_str(),request->feature_id.c_str(),unsigned(verdict.status),
              verdict.reason.c_str(),verdict.residuals.size());
        });
    timing_pub_ = create_publisher<hb_robot_interfaces::msg::SchedulingDiagnostics>("~/timing", rclcpp::QoS(10).best_effort());
    timing_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      timing_pub_->publish(timing_.snapshot(now(), "inspect_cut_platform_motion_monitor"));
    });
    // Platform supervision is the inspection motion interlock. No TaskState or
    // torch-status subscription: BT admission/evidence validation owns lineage.
    platform_timer_ = supervision_node.create_wall_timer(std::chrono::milliseconds(50), [this] {
      const auto entry = Clock::now();
      timing_.timer(entry);
      supervisePlatformMotion();
      timing_.duration(entry);
    }, supervision_callbacks_);
    supervision_receiver_->start();
    RCLCPP_INFO(get_logger(), "[KERF SUPERVISION] receiver=%s isolated_context=1 "
        "motion_interlock=platform_supervision platform_receive_timeout_ms=750 task_state_gate=disabled",
        supervision_node.get_fully_qualified_name());
    RCLCPP_INFO(get_logger(), "[KERF ACQUISITION] required_integrations=%zu "
        "total_deadline=none relevant_return_target=%zu (diagnostic only); camera timeouts retry",
        min_capture_frames_, min_feature_points_);
    server_ = rclcpp_action::create_server<Action>(
        this, "inspect_cut",
        [this](const auto &, std::shared_ptr<const Action::Goal> goal) {
          const auto &p = goal->estimate.pose;
          const Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y,
                                     p.orientation.z);
          if (goal->cut_id.empty() || goal->estimate.header.frame_id != frame_ ||
              !hb_perception::ProfileLibrary::find(goal->estimate.profile_name) ||
              !std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
              !std::isfinite(p.position.z) || !q.coeffs().allFinite() ||
              std::abs(q.norm() - 1.0) > 1e-3 || !std::isfinite(goal->sample_spacing) ||
              goal->sample_spacing < 0 || !std::isfinite(goal->camera_standoff) ||
              goal->camera_standoff < 0 || goal->samples_per_viewpoint > 100)
            return rclcpp_action::GoalResponse::REJECT;
          const std::set<std::string> scope(goal->required_segments.begin(),
                                            goal->required_segments.end());
          if (scope.empty() || scope.size() != goal->required_segments.size() || scope.count(""))
            return rclcpp_action::GoalResponse::REJECT;
          // Never take the platform mutex while holding state_mutex_: the
          // platform wait invokes our cancellation predicate under its own lock.
          if (!stability_->stable()) {
            RCLCPP_WARN(get_logger(), "[KERF ADMISSION] platform not stable: %s",
                        stability_->reason().c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (busy_.load() || shutting_down_.load())
            return rclcpp_action::GoalResponse::REJECT;
          finishing_.store(false);
          interrupted_ = false;
          interruption_reason_.clear();
          motion_active_ = false;
          inspection_phase_.store("admission");
          busy_.store(true);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const auto &) {
          interrupt("operator canceled inspection");
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const auto &handle) {
          if (worker_.joinable())
            worker_.join();
          worker_ = std::thread([this, handle] {
            try {
              run(handle);
            } catch (const std::exception &error) {
              RCLCPP_ERROR(get_logger(), "[KERF WORKER] terminal reporting failed: %s",
                           error.what());
              if (rclcpp::ok() && handle->is_active()) {
                auto failed = std::make_shared<Action::Result>();
                failed->success = false;
                failed->result_code = Action::Result::MOTION_FAILED;
                failed->evidence.registration_valid = false;
                failed->message = error.what();
                try {
                  if (handle->is_canceling())
                    handle->canceled(failed);
                  else
                    handle->abort(failed);
                } catch (const std::exception &) {
                }
              }
            }
            std::lock_guard<std::mutex> commands(motion_command_mutex_);
            std::lock_guard<std::mutex> lock(state_mutex_);
            busy_.store(false);
            inspection_phase_.store("idle");
          });
        });
  }

private:
  using Clock = std::chrono::steady_clock;
  std::size_t boundedCount(const std::string &name, int fallback, int maximum) {
    const int value = declare_parameter<int>(name, fallback);
    if (value < 1 || value > maximum)
      throw std::invalid_argument(name + " out of range");
    return static_cast<std::size_t>(value);
  }
  double positive(const std::string &name, double fallback) {
    const double v = declare_parameter<double>(name, fallback);
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument(name + " must be positive");
    return v;
  }
  std::optional<hb_perception::Observation>
  acquireFresh(hb_perception::CroppedRGBDAcquisition &capture, const rclcpp::Time &after,
               const std::function<bool()> &canceled) {
    const auto capture_window = std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000.0));

    uint32_t timeouts = 0;

    while (rclcpp::ok() && !canceled()) {
      const auto before = capture.diagnostics();
      auto observation = capture.acquireAfter(after, capture_window);

      // Authorization may have changed while
      // acquireAfter() was blocking.
      if (!rclcpp::ok() || canceled())
        return std::nullopt;

      if (observation)
        return observation;

      ++timeouts;
      const auto d = capture.diagnostics();
      RCLCPP_WARN(get_logger(),
          "[KERF RGBD WAIT] topic=%s timeouts=%u matched=%zu arrivals=%zu callbacks=%zu "
          "invalid=%zu resolved=%zu tf_failures=%zu executor_ticks=%zu",
          d.topic.c_str(), timeouts, d.matched_publishers,
          d.middleware_arrivals-before.middleware_arrivals, d.received-before.received,
          d.invalid-before.invalid, d.resolved-before.resolved,
          d.tf_failures-before.tf_failures, d.executor_ticks-before.executor_ticks);

      capture.logCaptureFailure(after);

      // Avoid a busy loop if the receiver returns
      // immediately rather than waiting for its window.
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    return std::nullopt;
  }
  // This predicate must NOT call PlatformSupervisionClient: waitForStable()
  // invokes its cancellation predicate while holding the platform mutex.
  bool inspectionValid() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return !shutting_down_.load() && (!busy_.load() || !interrupted_);
  }

  void supervisePlatformMotion() {
    bool interrupted = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!busy_.load() || finishing_.load() || !motion_active_)
        return;
      interrupted = interrupted_;
    }
    if (interrupted) {
      // A STOP sent before a late action goal acceptance must be repeated.
      stopInterruptedMotion();
      return;
    }
    if (stability_->stable()) return;
    // The sample is diagnostic; stable() above is the authoritative gate.
    const auto platform = stability_->snapshot();
    std::ostringstream reason;
    reason << "Platform supervision lost during inspection motion: " << stability_->reason()
           << " phase=" << inspection_phase_.load()
           << " state=" << static_cast<unsigned>(platform.state)
           << " supervision=" << platform.supervision_valid
           << " imu=" << platform.imu_stable
           << " hard_motion=" << platform.hard_motion_detected;
    interrupt(reason.str(), true);
  }

  void stopInterruptedMotion() {
    stop_pending_.store(true);
    stop_cv_.notify_one();
  }
  void performInterruptedStop() {
    // Keep STOP active while execute() is outstanding, including late goal
    // acceptance. A single STOP before goal acceptance can miss that motion.
    // The stop worker retries only during interrupted execution.
    std::lock_guard<std::mutex> commands(motion_command_mutex_);
    bool stop = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      stop = busy_.load() && interrupted_ && motion_active_;
    }
    if (stop && move_)
      move_->stop();
  }

  void interrupt(const std::string &reason, bool require_active_motion = false) {
    bool first = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (busy_.load() && !interrupted_ && (!require_active_motion || motion_active_)) {
        interrupted_ = true;
        interruption_reason_ = reason;
        first = true;
      }
    }
    stopInterruptedMotion();
    if (first)
      logInterruption(reason);
  }

  void logInterruption(const std::string& reason) {
    const auto d = timing_.snapshot(now(), "inspect_cut_platform_motion_monitor");
    RCLCPP_WARN(get_logger(), "[KERF INTERRUPT] %s max_monitor_lateness_ms=%.1f "
        "max_monitor_duration_ms=%.1f max_publish_duration_ms=%.1f",
        reason.c_str(), d.max_timer_lateness_ms, d.max_callback_duration_ms, d.max_publish_duration_ms);
  }

  template<class Publisher, class Message>
  void publishInspectionData(const Publisher& publisher, const Message& message) {
    auto copy=std::make_shared<Message>(message);
    diagnostic_output_->post(publisher->get_topic_name(),[publisher,copy]{publisher->publish(*copy);});
  }

  void updateSupport(const std::vector<KerfInProcess::Result>& results) {
    for(const auto& id:results) support_results_[{id.inspection_id,id.feature_id}]=id;
    while(support_results_.size()>16) support_results_.erase(support_results_.begin());
  }

  // ApproveMotion.message is bool in the supplied interface; some deployed
  // versions use string. Keep both source-compatible without changing messages.
  template<class Response>
  static void setApprovalMessage(Response& response, bool accepted, const std::string& text) {
    if constexpr (std::is_assignable_v<decltype(response.message)&, std::string>)
      response.message = text;
    else
      response.message = accepted;
  }

  void clearApproval() {
    std::lock_guard<std::mutex> lock(approval_mutex_);
    approval_pending_ = approval_decided_ = motion_approved_ = false;
    approval_description_.clear();
    approval_cv_.notify_all();
  }

  enum class ApprovalOutcome { Approved, Rejected, Canceled };
  ApprovalOutcome waitForInspectionApproval(const moveit_msgs::msg::DisplayTrajectory& display,
      const std::string& description, const std::function<bool()>& canceled) {
    inspection_phase_.store("awaiting_approval");
    if (canceled()) return ApprovalOutcome::Canceled;
    {
      std::lock_guard<std::mutex> lock(approval_mutex_);
      approval_pending_ = approval_decided_ = motion_approved_ = false;
      approval_description_ = description;
      // Publish the complete, fixed route including return home before accepting
      // a decision. No planning occurs after this approval.
      display_traj_pub_->publish(display);
      approval_pending_ = require_plan_approval_;
    }
    if (!require_plan_approval_)
      return canceled() ? ApprovalOutcome::Canceled : ApprovalOutcome::Approved;
    RCLCPP_INFO(get_logger(), "Awaiting inspection motion approval: %s (service=%s)",
        description.c_str(), approval_service_->get_service_name());
    for (;;) {
      // The planning deadline does not include human review time. Live
      // authorization and cancellation still apply throughout the wait.
      if (canceled()) {
        clearApproval();
        return ApprovalOutcome::Canceled;
      }
      std::unique_lock<std::mutex> lock(approval_mutex_);
      if (approval_decided_) {
        const auto result = motion_approved_ ? ApprovalOutcome::Approved : ApprovalOutcome::Rejected;
        approval_pending_ = approval_decided_ = motion_approved_ = false;
        approval_description_.clear();
        return result;
      }
      approval_cv_.wait_for(lock, std::chrono::milliseconds(50));
    }
  }

  bool executeInspectionMotion(const Plan &plan, const std::function<bool()> &canceled) {
    if (canceled())
      return false;
    if (!stability_->waitForStable(
            std::chrono::milliseconds(static_cast<int64_t>(stability_timeout_ * 1000.0)), canceled)) {
      RCLCPP_WARN(get_logger(), "[KERF MOTION BLOCKED] %s", stability_->reason().c_str());
      return false;
    }
    {
      std::lock_guard<std::mutex> commands(motion_command_mutex_);
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (interrupted_ || shutting_down_.load())
        return false;
      motion_active_ = true;
    }
    const auto clear_motion = [this] {
      std::lock_guard<std::mutex> commands(motion_command_mutex_);
      std::lock_guard<std::mutex> lock(state_mutex_);
      motion_active_ = false;
    };
    try {
      supervisePlatformMotion();
      if (canceled()) {
        clear_motion();
        return false;
      }
      // MoveGroup and its action clients live for the lifetime of this server.
      const auto result = move_->execute(plan);
      clear_motion();
      return result == moveit::core::MoveItErrorCode::SUCCESS && !canceled();
    } catch (...) {
      interrupt("MoveGroup execution threw an exception");
      clear_motion();
      throw;
    }
  }

  static bool validRigidTransform(const Eigen::Isometry3d &pose) {
    if (!pose.matrix().allFinite())
      return false;
    const Eigen::Matrix3d rotation = pose.linear();
    return std::abs(rotation.determinant() - 1.0) < 1e-6 &&
           (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6);
  }

  // acquireAfter() applies one lower bound to BOTH image stamps. Keep separate
  // cursors so a small RGB/depth offset does not make the slower image compare
  // against the previous faster image. Never reuse either image as evidence.
  struct ObservationCursor {
    int64_t settled, observation, rgb, depth;
    explicit ObservationCursor(int64_t after)
        : settled(after), observation(after), rgb(after), depth(after) {}
    int64_t lowerBound() const { return std::max(settled, std::min(rgb, depth)); }
    bool advance(int64_t obs, int64_t color, int64_t aligned_depth) {
      const bool fresh = obs > observation && color > rgb && aligned_depth > depth &&
                         obs > settled && color > settled && aligned_depth > settled;
      observation = std::max(observation, obs);
      rgb = std::max(rgb, color);
      depth = std::max(depth, aligned_depth);
      return fresh;
    }
  };

  void publishCameraPoses(const geometry_msgs::msg::PoseArray &optical,
                          const Eigen::Isometry3d &link_from_optical) {
    poses_pub_->publish(optical);
    geometry_msgs::msg::PoseArray links;
    links.header = optical.header;
    for (const auto &pose : optical.poses) {
      Eigen::Isometry3d world_from_optical;
      tf2::fromMsg(pose, world_from_optical);
      const Eigen::Isometry3d world_from_link = world_from_optical * link_from_optical.inverse();
      links.poses.push_back(tf2::toMsg(world_from_link));
    }
    link_poses_pub_->publish(links);
  }

  hb_robot_interfaces::msg::KerfLaserProfile executeLaserSweep(const LaserSweepPlan& sweep,
      const Action::Goal& goal,const std::string& feature,
      const hb_robot::recovery::Evidence& evidence,const std::function<bool()>& canceled,uint64_t inspection_id,
      LaserLineBins& bins,const hb_robot_interfaces::msg::KerfLaserProfile& previous) {
    auto profile=previous;profile.inspection_id=inspection_id;
    profile.cut_id=goal.cut_id;profile.feature_id=feature;profile.source_plan_id=goal.source_plan_id;
    profile.local_context_id=goal.local_context.context_id;profile.geometry_version=goal.geometry_version;
    profile.pose_version=goal.pose_version;profile.execution_version=goal.execution_version;
    profile.source_execution_version=goal.source_execution_version;profile.attempted_intervals=goal.attempted_intervals;
    profile.sensor_frame=laser_config_.sensor_frame;profile.commanded_standoff_m=sweep.standoff;
    profile.commanded_speed_m_s=laser_config_.speed;profile.assumed_sensor_latency_bound_s=laser_config_.latency;
    const auto* group=move_->getRobotModel()->getJointModelGroup(group_);
    rclcpp::Time begin(0,0,get_clock()->get_clock_type()),end=begin;
    std::vector<LaserLineReceiver::Message> readings;
    for(size_t leg=0;leg<sweep.legs.size();++leg) {
      inspection_phase_.store(leg==0?"laser_entry":leg==1?"laser_sweep":"laser_return_to_station");
      if(canceled()) throw std::runtime_error("Laser sweep canceled");
      if(leg<2&&!laser_receiver_->ready(now()))
        throw std::runtime_error("Laser sweep blocked: predicate=fresh_gap_width_channel_and_sensor_frame");
      const auto& plan=sweep.legs[leg];auto actual=move_->getCurrentState(2.);
      if(!actual) throw std::runtime_error("Laser sweep: no current robot state");
      auto expected=*actual;moveit::core::robotStateMsgToRobotState(plan.start_state_,expected);
      if(laserJointDelta(*actual,expected,group)>.05)
        throw std::runtime_error("Laser sweep: robot moved since approval");
      {
        planning_scene_monitor::LockedPlanningSceneRO locked(scene_monitor_);
        auto scene=motion::workpieceTransitScene(
            goal.local_context.context_id.empty()?locked->diff():localCutScene(locked->diff(),goal.local_context),
            transit_options_.workpiece_clearance_m);
        if(!scene->isPathValid(plan.start_state_,plan.trajectory_,group_)||
            (!goal.local_context.context_id.empty()&&!motion::workpieceTransitScene(
                localCutScene(locked->diff(),CutLocalContext{}),transit_options_.workpiece_clearance_m)->isPathValid(
                plan.start_state_,plan.trajectory_,group_)))
          throw std::runtime_error("Laser sweep: approved path invalid in latest scene");
      }
      if(leg==1) {begin=now();laser_receiver_->begin();}
      if(!executeInspectionMotion(plan,canceled)) {
        laser_receiver_->stop();throw std::runtime_error("Laser sweep motion failed: leg="+std::to_string(leg));
      }
      if(leg==1) {
        end=now();
        // Let already-stamped serial replies arrive; do not move until closed.
        const auto until=Clock::now()+std::chrono::milliseconds(500);
        while(Clock::now()<until&&!canceled()) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        auto batch=laser_receiver_->take();readings=std::move(batch.first);profile.dropped_readings+=batch.second;
      }
    }
    // The subroutine ends at exactly the saved RGB-D/recovery station.
    auto current=move_->getCurrentState(2.);
    if(!current) throw std::runtime_error("Laser station return unconfirmed");
    auto expected=*current;
    const auto& tail=sweep.legs.back().trajectory_.joint_trajectory;
    for(size_t i=0;i<tail.joint_names.size();++i) expected.setVariablePosition(tail.joint_names[i],tail.points.back().positions.at(i));
    if(laserJointDelta(*current,expected,group)>.05) throw std::runtime_error("Laser station return outside joint tolerance");
    profile.sweep_completed=true;
    inspection_phase_.store("laser_evidence_mapping");
    std::map<std::string,size_t> reasons;
    std::set<int64_t> seen_stamps;
    size_t located=0;
    for(const auto& raw:readings) {
      if(canceled()) throw std::runtime_error("Laser evidence canceled");
      const rclcpp::Time request(raw.request_stamp,get_clock()->get_clock_type());
      const rclcpp::Time reply(raw.header.stamp,get_clock()->get_clock_type());
      // These are host acquisition intervals, not sensor exposure stamps.
      if(request<begin||reply>end) continue;
      ++profile.received_readings;
      hb_robot_interfaces::msg::KerfLaserSample sample;
      sample.bin_index=sample.sample_index=-1;sample.width_m=std::numeric_limits<double>::quiet_NaN();
      sample.s=sample.cross_track_m=sample.standoff_m=sample.position_uncertainty_m=sample.width_m;
      sample.sequence=raw.sequence;sample.raw_width_mm=raw.raw_value_mm;sample.sensor_quality=raw.quality;
      sample.request_stamp=raw.request_stamp;sample.reply_stamp=raw.header.stamp;
      rclcpp::Time midpoint=reply;
      if(reply<request||!seen_stamps.insert(reply.nanoseconds()).second) sample.reason="invalid_or_duplicate_timestamp";
      else {
        const auto early=request-rclcpp::Duration::from_seconds(laser_config_.latency);
        midpoint=early+rclcpp::Duration(std::chrono::nanoseconds((reply-early).nanoseconds()/2));
        if(early<begin) sample.reason="exposure_interval_before_sweep";
        else try {
          const auto pose_at=[&](const rclcpp::Time& stamp) {
            return tf2::transformToEigen(tf_->lookupTransform(frame_,laser_config_.sensor_frame,stamp));
          };
          const auto pose=pose_at(midpoint),first=pose_at(early),last=pose_at(reply);
          const double uncertainty=.5*((last.translation()-first.translation()).norm()+
              laser_config_.standoff*Eigen::AngleAxisd(last.linear()*first.linear().transpose()).angle());
          auto measurement_config=laser_config_;measurement_config.standoff=sweep.standoff;
          sample=locateLaserReading(raw,sweep.geometry,pose,measurement_config,evidence.segments,feature,uncertainty,sweep.cross_track_offset);
          ++located;
        } catch(const tf2::TransformException&) {sample.reason="exposure_time_tf_unavailable";}
      }
      sample.header.frame_id=frame_;sample.header.stamp=midpoint;
      sample.cut_id=goal.cut_id;sample.feature_id=feature;sample.source_plan_id=goal.source_plan_id;
      sample.local_context_id=goal.local_context.context_id;sample.execution_version=goal.execution_version;
      for(const auto& interval:goal.attempted_intervals)
        if(interval.segment_id==feature&&sample.bin_index>=0&&sample.s>=interval.s0&&sample.s<=interval.s1)
          sample.in_attempted_interval=true;
      if(sample.accepted) ++profile.accepted_readings;
      ++reasons[sample.reason];bins.add(sample);laser_sample_pub_->publish(sample);
    }
    profile.header.frame_id=frame_;profile.header.stamp=end;profile.bins=bins.finish();
    profile.registration_valid=previous.registration_valid || located>0;profile.cut_through_verified=false;
    profile.message="Laser sweep complete: gap-edge evidence only; missing/invalid cells unknown; no separation verdict";
    profile.message+="; planned_cross_track_m="+std::to_string(sweep.cross_track_offset);
    profile.message+="; planned_standoff_m="+std::to_string(sweep.standoff);
    RCLCPP_INFO(get_logger(),"[KERF LASER MAPPING] feature=%s planned_cross_track_mm=%.3f tracking_tolerance_mm=%.3f; sample.cross_track_m retains absolute offset; s uses original feature, scalar width has no gap-centre output",
        feature.c_str(),sweep.cross_track_offset*1000,laser_config_.cross_track*1000);
    RCLCPP_INFO(get_logger(),"[KERF LASER] feature=%s received=%u accepted=%u dropped=%u bins=%zu standoff_mm=%.1f; returned_to_station=1 cut_through_verified=0",
        feature.c_str(),profile.received_readings,profile.accepted_readings,profile.dropped_readings,profile.bins.size(),laser_config_.standoff*1000);
    for(const auto& reason:reasons) RCLCPP_INFO(get_logger(),"[KERF LASER REASON] feature=%s predicate=%s count=%zu",feature.c_str(),reason.first.c_str(),reason.second);
    for(const auto& bin:profile.bins) RCLCPP_DEBUG(get_logger(),
        "[KERF LASER BIN] feature=%s s=[%.5f,%.5f] cells=%u/%u valid=%u rejected=%u width_mm=%.3f min_mm=%.3f max_mm=%.3f through=0",
        feature.c_str(),bin.interval.s0,bin.interval.s1,bin.covered_cells,bin.sample_cells,bin.accepted_readings,
        bin.rejected_readings,bin.median_width_m*1000,bin.min_width_m*1000,bin.max_width_m*1000);
    if(inference_) updateSupport(inference_->laser(profile));
    publishInspectionData(laser_profile_pub_,profile);
    return profile;
  }

  void run(const std::shared_ptr<Handle> &handle) {
    auto result = std::make_shared<Action::Result>();
    bool measurement_pending=false;
    std::vector<LaserSweepDiagnostic> laser_diagnostics;
    size_t laser_next_candidate=0;
    laser_markers_pub_->publish(laserSweepMarkers(laser_diagnostics,frame_,now()));
    result->measurement_strategy=measurement_strategy_;
    const auto diagnostic_goal=handle->get_goal();
    diagnostics_->begin(diagnostic_goal->cut_id,
        diagnostic_goal->required_segments.size()==1?diagnostic_goal->required_segments.front():"multiple",
        diagnostic_goal->execution_version,diagnostic_goal->local_context.context_id);
    uint8_t exception_code = Action::Result::PLANNING_FAILED;
    hb_perception::PointCloud cloud;
    auto finish = [&](uint8_t code, std::string message) {
      if(laser_receiver_) laser_receiver_->stop();
      clearApproval();
      if (code == Action::Result::SUCCESS)
        supervisePlatformMotion();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (interrupted_) {
          code = Action::Result::CANCELLED;
          message += "; interruption: " + interruption_reason_;
        }
        // No more movement/acquisition after this point; hold admission until
        // the action result is delivered, but do not invalidate completed data
        // because cloud serialization takes time. Downstream rechecks live state.
        finishing_.store(true);
        inspection_phase_.store("result_publication");
      }
      if (handle->is_canceling())
        code = Action::Result::CANCELLED;
      result->success = code == Action::Result::SUCCESS;
      result->result_code = code;
      result->interpretation = Action::Result::INCONCLUSIVE;
      result->cut_complete = false;
      result->confidence = 0;
      result->message = message;
      const auto goal = handle->get_goal();
      result->evidence.header.stamp = now();
      result->evidence.header.frame_id = "workpiece";
      result->evidence.cut_id = goal->cut_id;
      result->evidence.geometry_version = goal->geometry_version;
      result->evidence.pose_version = goal->pose_version;
      result->evidence.execution_version = goal->execution_version;
      result->evidence.local_context_id = goal->local_context.context_id;
      result->evidence.registration_valid = result->success;
      if (!infer_evidence_)
        result->evidence.unknown_fraction = 1.0;
      pcl::toROSMsg(cloud, result->kerf_cloud);
      result->kerf_cloud.header.frame_id = frame_;
      result->kerf_cloud.header.stamp = now();
      publishInspectionData(cloud_pub_, result->kerf_cloud);
      // A late cancellation/supervision loss must invalidate even partially
      // collected evidence. Partial observations remain available for diagnosis.
      {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (interrupted_ || handle->is_canceling()) {
        result->success = false;
        result->result_code = Action::Result::CANCELLED;
        result->evidence.registration_valid = false;
        if (interrupted_ && result->message.find(interruption_reason_) == std::string::npos)
          result->message += "; interruption: " + interruption_reason_;
      }
      }
      const auto candidates=measurement_pending?std::string("withheld_pending_measurements"):kerfRecutSummary(result->evidence);
      if(result->success && result->evidence.use_kerf_support)
        result->message+="; recut_candidates={"+candidates+
            "} measurement_intervals={"+kerfMeasurementSummary(result->evidence)+
            "} coordinates=original_feature known_recuts_independent_of_pending=1 approval=required_for_recut; "+
            hb_robot::recovery::evaluateOperationalSupport(result->evidence).reason;
      diagnostics_->finish(result->evidence,result->message);
      for(auto& profile:result->laser_profiles) {
        const bool preserve=measurement_pending && result->result_code==Action::Result::ACQUISITION_FAILED;
        profile.registration_valid=profile.registration_valid&&(result->success || preserve);
        if(preserve) profile.message+="; valid completed measurements retained; additional evidence needed";
        else if(!result->success) profile.message+="; inspection interrupted: "+result->message;
        if(inference_) {
          try {updateSupport(inference_->laser(profile));}
          catch(const std::exception& e) {RCLCPP_WARN(get_logger(),"[KERF FINAL DIAGNOSTIC] %s",e.what());}
        }
        publishInspectionData(laser_profile_pub_,profile);
      }
      // Diagnostic topics retain the full cloud/profile. The BT consumes only
      // evidence; never send the same multi-megabyte cloud in its action reply.
      const auto payload=compactInspectionReply(*result);
      if (result->success)
        RCLCPP_INFO(get_logger(), "[KERF RESULT] %s", result->message.c_str());
      else
        RCLCPP_ERROR(get_logger(), "[KERF RESULT] code=%u views=%u/%u points=%zu: %s",
                     static_cast<unsigned>(result->result_code), result->viewpoints_captured,
                     result->viewpoints_requested, cloud.size(), result->message.c_str());
      inspection_phase_.store("result_dispatch");
      const auto dispatch_started=Clock::now();
      RCLCPP_INFO(get_logger(),"[KERF ACTION RESULT SEND] cut=%s feature=%s inspection=%llu success=%d code=%u "
          "payload_bytes=%zu diagnostic_cloud_bytes=%zu diagnostic_laser_profiles=%zu "
          "recut_candidates={%s}; cloud=/inspect_cut_server/kerf_cloud laser=/inspect_cut_server/laser_profile",
          goal->cut_id.c_str(),goal->required_segments.size()==1?goal->required_segments.front().c_str():"multiple",
          static_cast<unsigned long long>(result->evidence.identifications.empty()?0:result->evidence.identifications.front().inspection_id),
          int(result->success),unsigned(result->result_code),payload.serialized_bytes,
          payload.diagnostic_cloud_bytes,payload.diagnostic_laser_profiles,candidates.c_str());
      if (handle->is_canceling())
        handle->canceled(result);
      else if (result->success)
        handle->succeed(result);
      else
        handle->abort(result);
      RCLCPP_INFO(get_logger(),"[KERF ACTION RESULT SENT] cut=%s elapsed_ms=%.1f "
          "terminal_call_returned=1; BT must log KERF ACTION RESULT RECEIVED",
          goal->cut_id.c_str(),std::chrono::duration<double,std::milli>(Clock::now()-dispatch_started).count());
    };
    auto canceled = [&] {
      if (handle->is_canceling())
        interrupt("operator canceled inspection");
      if (!rclcpp::ok() || shutting_down_.load())
        interrupt("server shutdown");
      return handle->is_canceling() || !rclcpp::ok() || shutting_down_.load() || !inspectionValid();
    };
    try {
      const auto goal = handle->get_goal();
      const uint64_t inspection_id=static_cast<uint64_t>(now().nanoseconds());
      const bool reuse_station=!goal->local_context.context_id.empty();
      if(reuse_station) {
        const auto& c=goal->local_context;
        if(!cutContextReady(c) || c.cut_id!=goal->cut_id || c.header.frame_id!=frame_ ||
            goal->required_segments!=std::vector<std::string>{c.feature_id} ||
            c.baseline.geometry_version!=goal->geometry_version ||
            c.baseline.pose_version!=goal->pose_version || c.camera_link!=camera_ ||
            c.estimate.profile_name!=goal->estimate.profile_name || c.estimate.pose!=goal->estimate.pose)
          throw std::runtime_error("Stored local inspection context does not match goal/baseline");
      }
      auto profile = *hb_perception::ProfileLibrary::find(goal->estimate.profile_name);
      result->evidence = initializeEvidence(profile, goal->required_segments, ray_config_);
      result->evidence.use_kerf_support=kerf_support_policy_;
      result->evidence.cut_id=goal->cut_id;
      result->evidence.geometry_version=goal->geometry_version;
      result->evidence.pose_version=goal->pose_version;
      result->evidence.execution_version=goal->execution_version;
      result->evidence.local_context_id=goal->local_context.context_id;
      // Keep the full boundary for ray intersections, but route only the requested features.
      profile.cut_features.erase(
          std::remove_if(profile.cut_features.begin(), profile.cut_features.end(),
                         [&](const auto &f) {
                           return std::find(goal->required_segments.begin(),
                                            goal->required_segments.end(),
                                            f.name) == goal->required_segments.end();
                         }),
          profile.cut_features.end());
      Eigen::Isometry3d world_from_cut;
      tf2::fromMsg(goal->estimate.pose, world_from_cut);
      auto projection=kerfProjectionGeometry(world_from_cut,goal->local_context,
          goal->source_plan_id,goal->source_execution_version,goal->attempted_intervals);
      for(const auto& feature:goal->required_segments) {
        hb_robot_interfaces::msg::CutAxisTrajectory::ConstSharedPtr saved;
        {std::lock_guard<std::mutex> lock(seed_mutex_);
          for(auto it=axis_paths_.rbegin();it!=axis_paths_.rend();++it)
            if((*it)->plan_id==goal->source_plan_id && (*it)->feature_id==feature &&
                (*it)->cut_id==goal->cut_id && (*it)->execution_version==goal->source_execution_version &&
                (*it)->geometry_version==goal->geometry_version && (*it)->pose_version==goal->pose_version) {saved=*it;break;}
        }
        if(saved && saved->header.frame_id==frame_) {
          try {projection.axis_paths.push_back(kerfAxisTrajectory(*saved,move_->getRobotModel(),group_));}
          catch(const std::exception& e) {RCLCPP_WARN(get_logger(),"[KERF AXIS OVERLAY] unavailable: %s",e.what());}
        }
      }
      RCLCPP_INFO(get_logger(),"[KERF AXIS OVERLAY] plan=%s matched_paths=%zu source=executable_planned_fk; not measured kerf or arc proof",
          goal->source_plan_id.c_str(),projection.axis_paths.size());
      RCLCPP_INFO(get_logger(),"[KERF PROJECTION SOURCE] plan=%s motion_execution=%llu context=%s evidence_scope=full_feature attempted_intervals=%zu",
          goal->source_plan_id.c_str(),static_cast<unsigned long long>(goal->source_execution_version),
          goal->local_context.context_id.c_str(),goal->attempted_intervals.size());
      const auto cut_from_world = world_from_cut.inverse();
      // Clear old visualization/evidence before calibration or planning.
      geometry_msgs::msg::PoseArray poses;
      poses.header.frame_id = frame_;
      poses.header.stamp = now();
      poses_pub_->publish(poses);
      link_poses_pub_->publish(poses);
      sensor_msgs::msg::PointCloud2 empty;
      pcl::toROSMsg(cloud, empty);
      empty.header = poses.header;
      cloud_pub_->publish(empty);
      if (profile.cut_features.empty()) {
        finish(Action::Result::PLANNING_FAILED, "No requested material features");
        return;
      }

      if (!rgbd_acquisition_) {
        finish(Action::Result::ACQUISITION_FAILED, "RGB-D acquisition receiver not initialized");
        return;
      }

      auto &capture = *rgbd_acquisition_;

      exception_code = Action::Result::STABILITY_TIMEOUT;

      if (!stability_->waitForStable(
              std::chrono::milliseconds(static_cast<int64_t>(stability_timeout_ * 1000.0)),
              canceled)) {
        finish(canceled() ? Action::Result::CANCELLED : Action::Result::STABILITY_TIMEOUT,
               "Platform not stable before RGB-D calibration: " + stability_->reason());

        return;
      }

      exception_code = Action::Result::ACQUISITION_FAILED;

      auto calibration = acquireFresh(capture, now(), canceled);

      if (!calibration) {
        finish(canceled() ? Action::Result::CANCELLED : Action::Result::ACQUISITION_FAILED,
               "Initial RGB-D acquisition interrupted");

        return;
      }

      if (!calibration->rgb || !calibration->depth_to_rgb || !calibration->rgb_camera_info) {
        finish(Action::Result::ACQUISITION_FAILED, "Incomplete initial RGB-D observation");
        return;
      }
      const auto &info = *calibration->rgb_camera_info;
      if (info.width == 0 || info.height == 0 || !std::isfinite(info.k[0]) ||
          !std::isfinite(info.k[4]) || !std::isfinite(info.k[2]) || !std::isfinite(info.k[5]) ||
          info.k[0] <= 0 || info.k[4] <= 0) {
        finish(Action::Result::REGISTRATION_FAILED, "Invalid RGB optical camera intrinsics");
        return;
      }
      if (canceled() || !stability_->stable()) {
        finish(Action::Result::STABILITY_TIMEOUT,
               "Calibration interrupted or platform no longer stable");
        return;
      }
      const std::string optical_frame = info.header.frame_id;
      if (optical_frame.empty() || calibration->camera_pose.child_frame_id != optical_frame ||
          calibration->camera_pose.header.frame_id != frame_) {
        finish(Action::Result::REGISTRATION_FAILED,
               "RGB-D calibration and optical TF frames disagree");
        return;
      }
      // A body link (+X forward) and its RGB optical child (+Z forward) are not
      // interchangeable. Use the driver's calibrated rotation AND translation.
      exception_code = Action::Result::REGISTRATION_FAILED;
      const Eigen::Isometry3d link_from_optical = tf2::transformToEigen(tf_->lookupTransform(
          camera_, optical_frame, calibration->stamp, rclcpp::Duration::from_seconds(1.0)));
      const Eigen::Isometry3d world_from_optical = tf2::transformToEigen(calibration->camera_pose);
      if (!validRigidTransform(link_from_optical) || !validRigidTransform(world_from_optical)) {
        finish(Action::Result::REGISTRATION_FAILED, "Invalid calibrated camera transformation");
        return;
      }

      if (canceled()) {
        finish(Action::Result::CANCELLED, "Interrupted before route planning");
        return;
      }
      auto start = move_->getCurrentState(5.0);
      if (!start) {
        finish(Action::Result::PLANNING_FAILED, "No current robot state");
        return;
      }
      start->update();
      const auto *jmg = start->getJointModelGroup(group_);
      if (!jmg)
        throw std::runtime_error("Inspection joint group is absent");
      const auto &home_names = jmg->getDefaultStateNames();
      if (std::find(home_names.begin(), home_names.end(), inspection_home_state_) == home_names.end()) {
        finish(Action::Result::PLANNING_FAILED, "SRDF home state is missing: " + inspection_home_state_);
        return;
      }
      auto home = std::make_shared<moveit::core::RobotState>(*start);
      home->setToDefaultValues(jmg, inspection_home_state_);
      home->update();
      // Use a deterministic calibrated optical roll reference from inspection_home.
      const Eigen::Isometry3d reference_optical =
          home->getGlobalLinkTransform(camera_) * link_from_optical;
      auto stations = motion::inspectionStations(
          profile, world_from_cut, goal->sample_spacing > 0 ? goal->sample_spacing : spacing_,
          goal->camera_standoff > 0 ? goal->camera_standoff : standoff_,
            reference_optical.linear(), reuse_station || center_only_);
      moveit::core::RobotStatePtr shared_station;
      if(reuse_station) {
        const auto& c=goal->local_context;
        if(c.optical_frame!=optical_frame) throw std::runtime_error("Stored station optical frame changed");
        shared_station=motion::inspectionSeedState(c.station,*start,jmg);
        if(!shared_station || stations.empty()) throw std::runtime_error("Stored station joint state invalid");
        // Check bookkeeping before spending time on the laser sweep. Use the
        // same per-joint tolerance as the producer, not RobotState::distance's
        // sum across joints. Keep the actual validated trajectory unchanged.
        std::string home_endpoints;
        const bool home_matches=motion::checkStoredRouteEndpoints(c.home_trajectory,
            *shared_station,*home,group_,home_endpoints);
        RCLCPP_INFO(get_logger(),"[KERF HOME ROUTE CHECK] feature=%s context=%s home=%s points=%zu %s",
            c.feature_id.c_str(),c.context_id.c_str(),inspection_home_state_.c_str(),
            c.home_trajectory.joint_trajectory.points.size(),home_endpoints.c_str());
        if(!home_matches) throw std::runtime_error("Stored home trajectory: "+home_endpoints);
        Eigen::Isometry3d optical_pose;tf2::fromMsg(c.optical_pose,optical_pose);
        const auto measured=shared_station->getGlobalLinkTransform(camera_)*link_from_optical;
        if(!measured.matrix().isApprox(optical_pose.matrix(),1e-4))
          throw std::runtime_error("Station calibration/model changed");
        stations.resize(1);stations.front().camera_poses={optical_pose};
        RCLCPP_INFO(get_logger(),"[KERF REUSE STATION] context=%s feature=%s; exact stored joints, no resampling",
            c.context_id.c_str(),c.feature_id.c_str());
      }
      result->viewpoints_requested = static_cast<uint32_t>(stations.size());
      poses.header.stamp = now();
      for (const auto &station : stations)
        poses.poses.push_back(tf2::toMsg(station.camera_poses.front()));
      publishCameraPoses(poses, link_from_optical);
      const Eigen::Quaterniond reference_rotation(reference_optical.linear());
      RCLCPP_INFO(get_logger(),
                  "[KERF STATIONS] count=%zu reference=%s optical frame=%s q_xyzw=[%.6f %.6f "
                  "%.6f %.6f] preview=%d",
                  stations.size(), inspection_home_state_.c_str(), optical_frame.c_str(), reference_rotation.x(),
                  reference_rotation.y(), reference_rotation.z(), reference_rotation.w(),
                  int(preview_));
      if (stations.empty()) {
        finish(Action::Result::PLANNING_FAILED, "No material features");
        return;
      }
      if (preview_) {
        finish(Action::Result::PLANNING_FAILED, "Preview only: calibrated optical/body viewpoints "
                                                "published; no motion or kerf acquisition");
        return;
      }
      motion::ExplorationRequest view_request = view_request_;
      view_request.roll_axis = Eigen::Vector3d::UnitZ();
      view_request.link_from_view = link_from_optical;
      const hb_perception::RawCameraProjection camera_projection(info);
      const auto seesTarget = [&](const Eigen::Isometry3d &optical_pose,
                                  const Eigen::Vector3d &target) {
        const Eigen::Vector3d p = optical_pose.inverse() * target;
        if (!p.allFinite() || p.z() <= 0.02 || p.z() > range_)
          return false;
        const auto uv=camera_projection.project(p);const double u=uv.x(),v=uv.y();
        return std::isfinite(u) && std::isfinite(v) && u >= 2 && v >= 2 && u + 2 < info.width &&
               v + 2 < info.height;
      };
      RCLCPP_INFO(get_logger(),
                  "[KERF CAMERA] ik_link=%s optical_frame=%s rgbd=%s position_tol=%.3f "
                  "roll_tol=%.3f samples=%zu solutions=%zu",
                  camera_.c_str(), optical_frame.c_str(), rgbd_topic_.c_str(), view_request.pos_tol,
                  view_request.roll_tol, view_request.num_candidates, max_view_solutions_);
      exception_code = Action::Result::PLANNING_FAILED;
      if (!scene_monitor_->requestPlanningSceneState("/get_planning_scene")) {
        finish(Action::Result::PLANNING_FAILED, "Could not synchronize the MoveIt planning scene");
        return;
      }
      planning_scene::PlanningSceneConstPtr scene;
      {
        planning_scene_monitor::LockedPlanningSceneRO locked(scene_monitor_);
        auto snapshot = locked->diff();snapshot->decoupleParent();scene=snapshot;
      }
      const auto nominal_scene=motion::workpieceTransitScene(
          reuse_station ? localCutScene(scene,CutLocalContext{}) : scene,transit_options_.workpiece_clearance_m);
      inspection_phase_.store("route_planning");
      if(reuse_station) scene=localCutScene(scene,goal->local_context);
      scene=motion::workpieceTransitScene(scene,transit_options_.workpiece_clearance_m);
      motion::CutCandidateGraph graph;
      std::vector<moveit::core::RobotStatePtr> states{start};
      const auto no_capture = stations.size();
      std::vector<std::size_t> station_ids{no_capture};
      const auto root = graph.addNode(0, 0);
      std::vector<motion::NodeId> previous{root};
      std::set<motion::EdgeId> local_edges;
      std::map<motion::EdgeId, Plan> plans;
      std::map<std::size_t,LaserSweepPlan> laser_sweeps;
      std::map<std::size_t,std::string> laser_failures;
      motion::GraphRoute route;
      motion::NodeId sink;
      // Scope ends before execution/acquisition. Nested edge budgets inherit
      // both this overall deadline and cancellation/supervision checks.
      {
        motion::PlanningBudget planning_budget(planning_timeout_, canceled);
        motion::PlanningBudgetScope planning_scope(planning_budget);
        motion::ExplorationPlanner explorer(move_->getRobotModel(), group_, camera_);
        hb_robot_interfaces::msg::CutInspectionSeeds::ConstSharedPtr cached;
        { std::lock_guard<std::mutex> lock(seed_mutex_); cached = cut_seeds_; }
        if (cached && !motion::inspectionSeedsMatch(*cached, goal->cut_id,
            goal->estimate.profile_name, group_, frame_, goal->geometry_version, goal->pose_version))
          cached.reset();
        std::size_t layer_base = 1;
        if(reuse_station) {
          const auto id=graph.addNode(layer_base++,0);
          states.push_back(std::make_shared<moveit::core::RobotState>(*shared_station));station_ids.push_back(0);
          graph.addEdge(root,id,start->distance(*shared_station,jmg));previous={id};
        } else for (std::size_t begin=0; begin<stations.size();) {
          motion::PlanningBudgetScope::check("inspection feature sampling");
          std::size_t end=begin+1;
          while (end<stations.size() && stations[end].feature==stations[begin].feature) ++end;
          const auto material=std::find_if(profile.cut_features.begin(),profile.cut_features.end(),
              [&](const auto& f){return f.name==stations[begin].feature;});
          if(material==profile.cut_features.end()) throw std::runtime_error("Inspection feature is absent");
          const Eigen::Vector3d feature_start=world_from_cut*Eigen::Vector3d(material->start.x(),material->start.y(),0);
          const Eigen::Vector3d feature_end=world_from_cut*Eigen::Vector3d(material->end.x(),material->end.y(),0);
          const Eigen::Vector3d outward=world_from_cut.linear()*Eigen::Vector3d(material->outward_normal.x(),material->outward_normal.y(),0);
          std::map<std::string,size_t> view_failures;
          const auto framed=[&](size_t,const Eigen::Isometry3d& pose) {
            const auto check=checkInspectionView(pose,feature_start,feature_end,outward,world_from_cut.linear().col(2),
                info.width,info.height,view_policy_,[&](const auto& p){return camera_projection.project(p);});
            if(!check) ++view_failures[check.failed];
            return bool(check);
          };
          RCLCPP_INFO(get_logger(),"[KERF VIEW POLICY] feature=%s optical_axis=+Z max_axis_and_incidence_deg=%.1f roll_limit_deg=%.1f position_radius_m=%.3f framing=full_feature",
              stations[begin].feature.c_str(),view_policy_.max_angle_rad*180/M_PI,view_request.roll_tol*180/M_PI,view_request.pos_tol);
          std::vector<moveit::core::RobotState> bases;
          std::vector<std::vector<double>> feature_joint_hints;
          if(cached) for(size_t i=0;i<cached->states.size();++i) {
            if(cached->features[i]!=stations[begin].feature) continue;
            if(auto state=motion::inspectionSeedState(cached->states[i],*start,jmg)) {
              std::vector<double> q;state->copyJointGroupPositions(jmg,q);feature_joint_hints.push_back(std::move(q));
            }
          }
          const auto near_cut=[&](size_t,const moveit::core::RobotState& state) {
            if(feature_joint_hints.empty()) return true; // Standalone inspection without cut hints.
            std::vector<double> q;state.copyJointGroupPositions(jmg,q);
            for(size_t i=0;i<feature_joint_hints.size();i+=2)
              if(cutStationBranchDistance(q,feature_joint_hints[i],
                  feature_joint_hints[std::min(i+1,feature_joint_hints.size()-1)])<=cut_station_radius_) return true;
            return false;
          };
          const auto add_seed = [&](const moveit::core::RobotState& state) {
            if (std::none_of(bases.begin(), bases.end(), [&](const auto& old) {
                return old.distance(state,jmg)<0.02;
            })) bases.push_back(state);
          };
          // Prefer this feature's cut branches, then allow other features as
          // hints (e.g. the opposite web face omitted from the cutting route).
          std::size_t reused = 0;
          if(cached) for(size_t i=0;i+1<cached->states.size();i+=2) {
            if(cached->features[i]!=stations[begin].feature || cached->features[i+1]!=cached->features[i]) continue;
            const auto a=motion::inspectionSeedState(cached->states[i],*start,jmg);
            const auto b=motion::inspectionSeedState(cached->states[i+1],*start,jmg);
            if(!a || !b) continue;
            std::vector<double> aq,bq;a->copyJointGroupPositions(jmg,aq);b->copyJointGroupPositions(jmg,bq);
            auto middle=*a;middle.setJointGroupPositions(jmg,cutStationJointSamples(aq,bq).front().positions);
            middle.update();add_seed(middle);
          }
          if (cached) for (bool same_feature : {true, false}) {
            for (std::size_t i=0; i<cached->states.size() && reused<8; ++i) {
              if ((cached->features[i]==stations[begin].feature)!=same_feature) continue;
              auto state = motion::inspectionSeedState(cached->states[i], *start, jmg);
              if (!state) continue;
              const auto old_size = bases.size();
              add_seed(*state);
              if (bases.size()!=old_size) ++reused;
            }
          }
          add_seed(*start); add_seed(*home);
          for (const auto& name : direction_seed_names_)
            if (auto posture=motion::namedCutPosture(*start,jmg,name)) add_seed(*posture);
          for (const auto from : previous) add_seed(*states[from]);
          std::vector<motion::IKSeed> seeds;
          for (const auto& base : bases) seeds.push_back({base, true});
          seeds.push_back({*start, false});
          seeds.push_back({*home, false});
          // Use the same bounded perturbation/global-branch generator as cutting.
          std::mt19937 rng(0);
          for (std::size_t i=2; i<seed_trials_; ++i) {
            auto seed=motion::sampleIKSeed(*start, &bases[(i-2)%bases.size()], jmg,
              i, 2, local_seed_radius_, rng);
            // As in cutting, a global branch gets a chance before local
            // warm starts can fill the retention quota.
            if (i==2) seeds.insert(seeds.begin()+std::min<std::size_t>(2,seeds.size()),std::move(seed));
            else seeds.push_back(std::move(seed));
          }
          std::vector<Eigen::Isometry3d> nominal;
          for (std::size_t i=begin; i<end; ++i) nominal.push_back(stations[i].camera_poses.front());
          // Same feature midpoint is the first seed above. Preserve its image
          // roll at the front-facing standoff, instead of imposing home roll.
          if(!feature_joint_hints.empty() && !bases.empty()) {
            const Eigen::Matrix3d seed_rotation=(bases.front().getGlobalLinkTransform(camera_)*link_from_optical).linear();
            for(auto& pose:nominal) pose=frontInspectionPose(pose.translation(),outward,seed_rotation);
          }
          motion::ExplorationPlanner::SweepSamplingResult sampled;
          // A solved cut endpoint is already a robot pose. Test its actual
          // camera view before solving IK for a different nominal camera pose.
          // Multi-station sweeps still use the continuous-branch sampler below.
          if(end-begin==1 && cached) {
            // A retry can still be sitting at a useful station. Check its
            // actual camera view before requesting any new camera motion.
            std::vector<moveit::core::RobotState> direct{*start};
            for(size_t i=0;i<cached->states.size();++i) {
              if(cached->features[i]!=stations[begin].feature) continue;
              auto a=motion::inspectionSeedState(cached->states[i],*start,jmg);
              if(!a) continue;
              direct.push_back(*a);
              // The publisher emits approach/retract pairs for each branch.
              if(i+1<cached->states.size() && cached->features[i+1]==cached->features[i] && i%2==0) {
                const auto b=motion::inspectionSeedState(cached->states[i+1],*start,jmg);
                if(b) {
                  std::vector<double> aq,bq;a->copyJointGroupPositions(jmg,aq);b->copyJointGroupPositions(jmg,bq);
                  auto middle=*a;middle.setJointGroupPositions(jmg,cutStationJointSamples(aq,bq).front().positions);
                  middle.update();direct.push_back(std::move(middle));
                }
              }
            }
            size_t checked=0,blocked=0,unframed=0;
            for(const auto& state:direct) {
              motion::PlanningBudgetScope::check("inspection existing cut station");
              ++checked;
              const Eigen::Isometry3d pose=state.getGlobalLinkTransform(camera_)*link_from_optical;
              if(!state.satisfiesBounds(jmg) || !near_cut(0,state) || !scene->isStateFeasible(state) || scene->isStateColliding(state,group_)) {++blocked;continue;}
              if(!framed(0,pose)) {++unframed;continue;}
              if(std::any_of(sampled.sweeps.begin(),sampled.sweeps.end(),[&](const auto& old) {
                  return old.front().robot_state.distance(state,jmg)<0.02;})) continue;
              motion::ViewSolution view(state);view.cam_pose=pose;view.nominal_pose=pose;
              sampled.sweeps.push_back({std::move(view)});
              if(sampled.sweeps.size()>=max_view_solutions_) break;
            }
            RCLCPP_INFO(get_logger(),"[KERF EXISTING STATIONS] feature=%s checked=%zu collision_or_bounds=%zu framing=%zu accepted=%zu IK=0",
                stations[begin].feature.c_str(),checked,blocked,unframed,sampled.sweeps.size());
          }
          if(sampled.sweeps.empty()) sampled=explorer.sampleSweep(seeds, nominal, view_request, scene,
              max_view_solutions_, local_consistency_, station_joint_step_,
              framed, canceled,near_cut);
          else if(sampled.sweeps.size()<max_view_solutions_) {
            // Keep bounded alternatives if an established view has an obstructed
            // connector. An optional IK timeout cannot erase the valid candidates.
            try {
              motion::PlanningBudget optional_sampling(3.0);
              motion::PlanningBudgetScope optional_scope(optional_sampling);
              auto alternatives=explorer.sampleSweep(seeds,nominal,view_request,scene,
                  max_view_solutions_-sampled.sweeps.size(),local_consistency_,station_joint_step_,
                  framed,canceled,near_cut);
              sampled.stats=alternatives.stats;
              sampled.continuation_failed=alternatives.continuation_failed;
              for(auto& sweep:alternatives.sweeps) sampled.sweeps.push_back(std::move(sweep));
            } catch(const motion::PlanningInterrupted& stopped) {
              if(stopped.reason==motion::PlanningInterrupted::Reason::Canceled) throw;
              motion::PlanningBudgetScope::check("inspection optional IK deadline");
              RCLCPP_INFO(get_logger(),"[KERF EXISTING STATIONS] optional IK budget exhausted; retaining %zu established views",sampled.sweeps.size());
            }
          }
          const auto& stats=sampled.stats;
          if (stats.stopped) {
            finish(Action::Result::CANCELLED,"Inspection sweep canceled or live supervision lost"); return;
          }
          RCLCPP_INFO(get_logger(),
            "[KERF SWEEP] feature=%s stations=%zu middle=%zu seeds=%zu reused_cut=%zu poses=%zu "
            "ik=%zu ik_failed=%zu collision=%zu framing=%zu joint_bound=%zu cut_radius=%.3f continuation_failed=%zu branches=%zu",
            stations[begin].feature.c_str(),end-begin,begin+(end-begin)/2+1,seeds.size(),reused,
            stats.candidates,stats.ik_attempts,stats.ik_failed,stats.collision_rejected,
            stats.view_rejected,stats.joint_rejected,cut_station_radius_,sampled.continuation_failed,sampled.sweeps.size());
          motion::PlanningBudgetScope::check("inspection feature sampled");
          for(const auto& failure:view_failures)
            RCLCPP_INFO(get_logger(),"[KERF VIEW REJECT] feature=%s predicate=%s count=%zu",
                stations[begin].feature.c_str(),failure.first.c_str(),failure.second);
          if (sampled.sweeps.empty()) {
            finish(Action::Result::PLANNING_FAILED,
              "No continuous inspection sweep for feature="+stations[begin].feature); return;
          }
          const auto visits=motion::inspectionSweepOrder(end-begin);
          std::vector<motion::NodeId> exits;
          for (const auto& sweep : sampled.sweeps) {
            motion::NodeId last=root;
            for (std::size_t k=0; k<visits.size(); ++k) {
              const auto& visit=visits[k];
              auto state=std::make_shared<moveit::core::RobotState>(sweep[visit.station].robot_state);
              const auto id=graph.addNode(layer_base+k,0);
              states.push_back(state);
              station_ids.push_back(visit.capture ? begin+visit.station : no_capture);
              if (k==0) {
                for (const auto from : previous) graph.addEdge(from,id,states[from]->distance(*state,jmg));
              } else {
                local_edges.insert(graph.addEdge(last,id,states[last]->distance(*state,jmg)));
              }
              last=id;
            }
            exits.push_back(last);
          }
          previous=std::move(exits);
          layer_base+=visits.size();
          begin=end;
        }
        // The return home remains mandatory and is checked before any execution.
        const auto home_id=graph.addNode(layer_base++,0);
        states.push_back(home);station_ids.push_back(no_capture);
        for (const auto from : previous) graph.addEdge(from,home_id,states[from]->distance(*home,jmg));
        sink=graph.addNode(layer_base,0);
        const auto final_edge=graph.addEdge(home_id,sink,0);
        graph.edge(final_edge).status=motion::TransitStatus::Valid;
        auto transit_options=transit_options_;
        transit_options.scene=scene;
        {
          if(!private_planner_) private_planner_=std::make_unique<PrivateScenePlanner>(shared_from_this());
          transit_options.request_plan_in_scene=[&](auto& group,auto& plan,const auto& transit_scene) {
            const auto pipeline = group.getPlanningPipelineId();
            const auto plugin = declarePlanningPipeline(*this, pipeline);
            if (announced_pipelines_.insert(pipeline).second)
              RCLCPP_INFO(get_logger(), "[KERF PIPELINE] pipeline=%s plugin=%s planner=%s",
                  pipeline.c_str(), plugin.c_str(), group.getPlannerId().c_str());
            return private_planner_->plan(group,plan,transit_scene);
          };
        }
        home->copyJointGroupPositions(jmg,transit_options.home_joints);
        std::string last_route_failure;
        for (;;) {
          motion::PlanningBudgetScope::check("inspection route search");
          route=graph.cheapestRoute(root,sink);
          if (!route.found()) {
            finish(Action::Result::PLANNING_FAILED,"No checked inspection route: "+last_route_failure); return;
          }
          bool complete=true;
          // Reject a bad local sweep before spending a long entry/exit budget.
          // Keep validating this route after success; only re-search on failure.
          auto validation_order=route.edges;
          std::stable_sort(validation_order.begin(),validation_order.end(),[&](auto a,auto b) {
            return local_edges.count(a)>local_edges.count(b);
          });
          for (const auto edge_id : validation_order) {
            auto& edge=graph.edge(edge_id);
            if (edge.status==motion::TransitStatus::Valid) continue;
            motion::PlanningBudgetScope::check("inspection transit");
            const bool local=local_edges.count(edge_id)>0;
            auto options=transit_options;
            const double edge_budget_s =
              local ? local_transit_budget_ : transit_budget_;
            // Reuse InspectProfile's transit portfolio with the same conservative
            // scaling. The nested budget still bounds every local/entry edge.
            if (local) {
              options.guided_max_ptp_calls=1;
              options.home_joints.clear();
            }
            std::optional<Plan> plan;
            // A single stationary view returning to its initial home has an
            // already-checked inverse route. Prefer it to an unrelated OMPL
            // search, which can find a multi-revolution detour for this edge.
            if(!reuse_station && stations.size()==1 && edge.to==home_id && start->distance(*home,jmg)<0.005) {
              for(const auto& retained:plans) {
                const auto& outbound=graph.edge(retained.first);
                if(outbound.from!=root || outbound.to!=edge.from) continue;
                Plan reverse;moveit::core::robotStateToRobotStateMsg(*states[edge.from],reverse.start_state_);
                reverse.trajectory_=motion::reverseStoppedTrajectory(retained.second.trajectory_);
                plan=std::move(reverse);
                RCLCPP_INFO(get_logger(),"[KERF ROUTE REUSE] return_home=reverse_checked_outbound; no return replanning");
                break;
              }
            }
            if(reuse_station && edge.to==home_id) {
              Plan retained;retained.start_state_=goal->local_context.home_start;
              retained.trajectory_=goal->local_context.home_trajectory;plan=retained;
              // Endpoints checked above; both collision scenes are still
              // revalidated below, before preview/approval and execution.
            } else if(!plan && states[edge.from]->distance(*states[edge.to],jmg)<0.005) {
              Plan hold;moveit::core::robotStateToRobotStateMsg(*states[edge.from],hold.start_state_);
              hold.trajectory_.joint_trajectory.joint_names=jmg->getVariableNames();
              trajectory_msgs::msg::JointTrajectoryPoint point;
              states[edge.from]->copyJointGroupPositions(jmg,point.positions);
              hold.trajectory_.joint_trajectory.points.push_back(point);plan=hold;
              RCLCPP_INFO(get_logger(),"[KERF ROUTE REUSE] already_at_target=1 target=%s; no transit planning or motion",
                  edge.to==home_id?inspection_home_state_.c_str():"inspection_station");
            } else if(reuse_station && edge.from==root && start->distance(*home,jmg)<0.005) {
              // RecoverCut returned home. The checked station->home route also
              // provides a home->station route; do not rediscover its IK branch.
              Plan retained;moveit::core::robotStateToRobotStateMsg(*home,retained.start_state_);
              retained.trajectory_=motion::reverseStoppedTrajectory(goal->local_context.home_trajectory);
              std::string endpoints;
              if(!motion::checkStoredRouteEndpoints(retained.trajectory_,*home,*shared_station,group_,endpoints))
                throw std::runtime_error("Reversed station home route: "+endpoints);
              plan=std::move(retained);
              RCLCPP_INFO(get_logger(),"[KERF ROUTE REUSE] home_to_station=reverse_checked_home_leg; current scene checks and approval still required");
            }
            const bool reused_plan=plan.has_value();
            try {
              motion::PlanningBudget edge_budget(edge_budget_s);
              motion::PlanningBudgetScope edge_scope(edge_budget);
              if(!plan) plan=motion::planTransit(*move_,get_logger(),*states[edge.from],*states[edge.to],options);
            } catch (const motion::PlanningInterrupted& stopped) {
              if (stopped.reason==motion::PlanningInterrupted::Reason::Canceled) throw;
              motion::PlanningBudgetScope::check("inspection transit deadline");
              RCLCPP_WARN(get_logger(),"[KERF TRANSIT] edge=%zu exhausted %.1fs budget",edge_id,edge_budget_s);
            }
            // A retained route deliberately includes established retract/station
            // waypoints. Its components were checked when constructed; treating
            // the concatenation as a newly sampled direct transit can falsely
            // classify that deliberate travel as a detour. Always recheck scenes.
            const bool travel_ok=plan && (reused_plan || !options.validate || options.validate(*plan));
            const bool corrected_ok=plan && scene->isPathValid(plan->start_state_,plan->trajectory_,group_);
            const bool nominal_ok=plan && (!reuse_station ||
                nominal_scene->isPathValid(plan->start_state_,plan->trajectory_,group_));
            bool laser_ok=true;
            if(plan&&travel_ok&&corrected_ok&&nominal_ok&&measurement_strategy_=="laser_line"&&
                station_ids[edge.to]<stations.size()) {
              const auto index=station_ids[edge.to];
              if(!laser_sweeps.count(edge.to)&&!laser_failures.count(edge.to)) {
                try {
                  const auto feature=std::find_if(profile.cut_features.begin(),profile.cut_features.end(),
                      [&](const auto& f){return f.name==stations[index].feature;});
                  if(feature==profile.cut_features.end()) throw std::runtime_error("Laser station feature missing");
                  if(!private_planner_) private_planner_=std::make_unique<PrivateScenePlanner>(shared_from_this());
                  auto laser_options=transit_options;laser_options.scene=scene;
                  laser_options.velocity_scaling=laser_config_.transit_velocity;
                  laser_options.acceleration_scaling=laser_config_.transit_acceleration;
                  laser_options.request_plan_in_scene=[&](auto& group,auto& candidate,const auto& transit_scene) {
                    declarePlanningPipeline(*this,group.getPlanningPipelineId());
                    return private_planner_->plan(group,candidate,transit_scene);
                  };
                  std::vector<LaserSweepSeed> laser_seeds;
                  if(cached) for(size_t k=0;k<cached->states.size();++k) {
                    if(cached->features[k]!=stations[index].feature) continue;
                    if(auto hint=motion::inspectionSeedState(cached->states[k],*states[edge.to],jmg))
                      laser_seeds.push_back({laser_seeds.empty()?"cut_approach_hint":"cut_retract_hint",*hint});
                    if(laser_seeds.size()==2) break;
                  }
                  if(laser_seeds.size()==2) {
                    auto mid=laser_seeds.front().state;
                    laser_seeds.front().state.interpolate(laser_seeds.back().state,.5,mid);mid.update();
                    laser_seeds.insert(laser_seeds.begin(),{"cut_midpoint_hint",std::move(mid)});
                  }
                  const size_t diagnostic_base=laser_next_candidate;
                  const auto observe=[&,diagnostic_base](const LaserSweepDiagnostic& event) {
                    auto d=event;d.candidate+=diagnostic_base;
                    laser_next_candidate=std::max(laser_next_candidate,d.candidate+1);
                    auto found=std::find_if(laser_diagnostics.begin(),laser_diagnostics.end(),
                        [&](const auto& old){return old.candidate==d.candidate;});
                    if(found==laser_diagnostics.end()) laser_diagnostics.push_back(d);else *found=d;
                    if(laser_diagnostics.size()>80) laser_diagnostics.erase(laser_diagnostics.begin());
                    laser_markers_pub_->publish(laserSweepMarkers(laser_diagnostics,frame_,now()));
                  };
                  const LaserLineGeometry laser_geometry(*feature,world_from_cut);
                  std::optional<LaserSweepPlan> retained;
                  hb_robot_interfaces::msg::InspectionLaserRoute::ConstSharedPtr saved_route;
                  if(reuse_station) {
                    {std::lock_guard<std::mutex> lock(laser_route_mutex_);
                      for(const auto& candidate:laser_routes_) if(candidate->context_id==goal->local_context.context_id)
                        saved_route=candidate;
                    }
                    if(saved_route) {
                      const Eigen::Isometry3d mount=states[edge.to]->getGlobalLinkTransform(camera_).inverse()*
                          states[edge.to]->getGlobalLinkTransform(laser_config_.sensor_frame);
                      std::string reason;
                      retained=reuseLaserRoute(*saved_route,goal->local_context.context_id,feature->name,frame_,
                          laser_geometry,laser_config_,mount,*states[edge.to],group_,scene,nominal_scene,reason);
                      RCLCPP_INFO(get_logger(),"[KERF LASER ROUTE REUSE] context=%s accepted=%d reason=%s; scene checks and approval unchanged",
                          goal->local_context.context_id.c_str(),int(bool(retained)),reason.c_str());
                    } else RCLCPP_INFO(get_logger(),"[KERF LASER ROUTE REUSE] context=%s cache_absent=1; bounded local planning fallback, no delivery wait",
                        goal->local_context.context_id.c_str());
                  }
                  if(!retained) retained=planLaserSweep(*move_,get_logger(),camera_,laser_geometry,
                      *states[edge.to],laser_config_,laser_options,nominal_scene,laser_seeds,observe,stations[index].feature);
                  else {
                    LaserSweepDiagnostic d;d.feature=feature->name;d.seed="retained_pre_cut_route";
                    d.stage="reused_checked_round_trip";d.predicate="accepted";
                    d.offset=retained->cross_track_offset;d.standoff=retained->standoff;
                    auto state=*states[edge.to];const auto& scan=retained->legs.at(1).trajectory_.joint_trajectory;
                    for(const auto& point:scan.points) {
                      state.setVariablePositions(scan.joint_names,point.positions);state.update();
                      d.solved_path.push_back(state.getGlobalLinkTransform(laser_config_.sensor_frame));
                    }
                    d.flip=d.solved_path.front().linear().col(2).dot(laser_geometry.line_axis)<0.;
                    d.targets=d.solved_path;d.steps=d.waypoint=d.solved_path.size()-1;
                    d.target=d.actual=d.solved_path.back();d.has_actual=true;d.s=1.;observe(d);
                  }
                  laser_sweeps.emplace(edge.to,std::move(*retained));
                } catch(const motion::PlanningInterrupted&) {throw;}
                  catch(const std::exception& error) {laser_failures[edge.to]=error.what();}
              }
              laser_ok=laser_sweeps.count(edge.to)>0;
            }
            if (!plan || !travel_ok || !corrected_ok || !nominal_ok || !laser_ok) {
              std::ostringstream detail;
              detail << "leg=" << (edge.to==home_id ? "station_to_home" :
                  edge.from==root ? "current_to_station" : "station_sweep")
                  << " reused=" << reused_plan << " plan_present=" << bool(plan)
                  << " travel_valid=" << travel_ok << " corrected_scene_valid=" << corrected_ok
                  << " nominal_scene_valid=" << nominal_ok << " laser_sweep_valid=" << laser_ok;
              if(!laser_ok) detail << " laser_failure='" << laser_failures.at(edge.to) << "'";
              last_route_failure=detail.str();
              RCLCPP_WARN(get_logger(),"[KERF TRANSIT REJECT] %s",last_route_failure.c_str());
              if(reuse_station) {
                if(plan&&travel_ok&&corrected_ok&&nominal_ok&&!laser_ok)
                  finish(Action::Result::PLANNING_FAILED,"Saved inspection station route is valid; the additional laser sweep failed: "+laser_failures.at(edge.to));
                else finish(Action::Result::PLANNING_FAILED,"Saved inspection route rejected: "+last_route_failure);
                return;
              }
              edge.status=motion::TransitStatus::Invalid;
              complete=false;
              RCLCPP_WARN(get_logger(),"[KERF TRANSIT] edge=%zu local=%d failed; trying another middle branch",
                edge_id,local);
              break;
            }
            edge.status=motion::TransitStatus::Valid;
            edge.actual_cost=edge.estimated_cost;
            plans.emplace(edge_id,std::move(*plan));
          }
          if (complete) break;
        }
        motion::PlanningBudgetScope::check("inspection route complete");
      }
      {
        motion::PlanningBudget budget(planning_timeout_,canceled);
        motion::PlanningBudgetScope scope(budget);
        for(const auto id:route.nodes) {
          if(id==root||id==sink||station_ids[id]>=stations.size()) continue;
          const auto index=station_ids[id];
          const auto feature=std::find_if(profile.cut_features.begin(),profile.cut_features.end(),
              [&](const auto& f){return f.name==stations[index].feature;});
          if(feature==profile.cut_features.end()) throw std::runtime_error("Inspection station feature missing");
          // Retain the saved station's planned incidence; recheck its optical
          // direction and complete feature framing against the corrected geometry.
          const auto optical=states[id]->getGlobalLinkTransform(camera_)*link_from_optical;
          const Eigen::Vector3d a=world_from_cut*Eigen::Vector3d(feature->start.x(),feature->start.y(),0);
          const Eigen::Vector3d b=world_from_cut*Eigen::Vector3d(feature->end.x(),feature->end.y(),0);
          const Eigen::Vector3d normal=world_from_cut.linear()*Eigen::Vector3d(feature->outward_normal.x(),feature->outward_normal.y(),0);
          const auto view=checkInspectionView(optical,a,b,normal,world_from_cut.linear().col(2),
              info.width,info.height,view_policy_,[&](const auto& p){return camera_projection.project(p);},reuse_station);
          RCLCPP_INFO(get_logger(),"[KERF SAVED VIEW CHECK] feature=%s saved=%d incidence_policy=%s axis_deg=%.3f incidence_deg=%.3f limit_deg=%.3f framed=%zu/%zu pixel_margin=%.2f result=%s",
              feature->name.c_str(),int(reuse_station),reuse_station?"retain_planned":"enforce",
              view.axis_angle_rad*180/M_PI,view.incidence_rad*180/M_PI,view_policy_.max_angle_rad*180/M_PI,
              view.visible,view.required,view.pixel_margin,view?"accepted":view.failed.c_str());
          if(!view) throw std::runtime_error("Inspection station rejected: feature="+feature->name+" predicate="+view.failed+
              " axis_deg="+std::to_string(view.axis_angle_rad*180/M_PI)+" incidence_deg="+
              std::to_string(view.incidence_rad*180/M_PI)+" framed="+std::to_string(view.visible)+"/"+std::to_string(view.required));
        }
      }
      poses.poses.clear();
      poses.header.stamp = now();
      for (const auto id : route.nodes) {
        if (id != root && id != sink && station_ids[id] < stations.size())
          poses.poses.push_back(
              tf2::toMsg(states[id]->getGlobalLinkTransform(camera_) * link_from_optical));
      }
      publishCameraPoses(poses, link_from_optical);
      RCLCPP_INFO(get_logger(),
                  "[KERF ROUTE] stations=%zu validated_transits=%zu; return_home included",
                  stations.size(), route.edges.size() - 1);
      moveit_msgs::msg::DisplayTrajectory display;
      display.model_id = move_->getRobotModel()->getName();
      for (const auto edge_id : route.edges) {
        if (graph.edge(edge_id).to == sink) continue;
        const auto& plan = plans.at(edge_id);
        if (display.trajectory.empty()) display.trajectory_start = plan.start_state_;
        display.trajectory.push_back(plan.trajectory_);
        const auto sweep=laser_sweeps.find(graph.edge(edge_id).to);
        if(sweep!=laser_sweeps.end()) for(size_t pass=0;pass<laser_measurement_passes_;++pass)
          for(const auto& leg:sweep->second.legs) display.trajectory.push_back(leg.trajectory_);
      }
      route_traj_pub_->publish(display);
      if (skip_motion_) {
        display_traj_pub_->publish(display);
        finish(Action::Result::PLANNING_FAILED,
               "skip_inspection_motion: complete route published; no motion or acquisition");
        return;
      }
      const auto approval = waitForInspectionApproval(display,
          measurement_strategy_=="laser_line"?
          "complete frontal RGB-D and up to "+std::to_string(laser_measurement_passes_)+
          " laser passes on this same approved route, including station round trips; repeat only for insufficient samples; stay at station if recut or more evidence needed, otherwise return home":
          "complete frontal RGB-D inspection route; stay at station if recut required, otherwise return home", canceled);
      if (approval != ApprovalOutcome::Approved) {
        finish(Action::Result::CANCELLED, approval == ApprovalOutcome::Rejected
            ? "Operator rejected kerf inspection route" : "Inspection approval invalidated or canceled");
        return;
      }
      // The approved route is fixed. Each leg still checks live authorization,
      // the actual start and the latest collision scene before execution.
      exception_code = Action::Result::MOTION_FAILED;
      const auto samples = std::max<uint32_t>(goal->samples_per_viewpoint, min_capture_frames_);
      std::set<std::size_t> captured_stations;
      bool support_collected=false,held_for_recut=false;
      moveit::core::RobotStatePtr final_endpoint=home;
      const auto collect_support=[&] {
        exception_code=Action::Result::ACQUISITION_FAILED;
      result->evidence.use_kerf_support=kerf_support_policy_;
      if(kerf_support_policy_) {
        inspection_phase_.store("kerf_support_result");
        const auto until=std::chrono::steady_clock::now()+std::chrono::duration<double>(support_wait_s_);
        bool complete=false;
        std::string previous_predicates;
        while(rclcpp::ok() && !canceled()) {
          result->evidence.identifications.clear();complete=true;
          std::string predicates;
          {
            updateSupport(inference_->refresh());
            for(const auto& feature:goal->required_segments) {
              const auto it=support_results_.find({inspection_id,feature});
              if(it==support_results_.end()) {complete=false;predicates+=feature+":missing_result ";continue;}
              const auto& id=it->second;
              hb_robot_interfaces::msg::KerfObservation expected;
              expected.inspection_id=inspection_id;expected.cut_id=goal->cut_id;expected.feature_name=feature;
              expected.source_plan_id=goal->source_plan_id;expected.source_execution_version=goal->source_execution_version;
              expected.geometry_version=goal->geometry_version;expected.pose_version=goal->pose_version;
              expected.local_context=goal->local_context;
              const auto mismatch=kerfSupportMismatch(id,expected);
              if(mismatch!="none") {complete=false;predicates+=feature+":"+mismatch+" ";continue;}
              result->evidence.identifications.push_back(id);
              complete=complete && id.process_complete && (measurement_strategy_!="laser_line" || id.laser_complete);
              if(!id.process_complete) predicates+=feature+":process_history_incomplete ";
              if(measurement_strategy_=="laser_line"&&!id.laser_complete) predicates+=feature+":laser_profile_incomplete ";
            }
          }
          if(predicates!=previous_predicates) {
            RCLCPP_INFO(get_logger(),"[KERF PROCESS HISTORY WAIT] inspection=%llu predicate=%s retained_features=%zu/%zu",
                static_cast<unsigned long long>(inspection_id),predicates.empty()?"none":predicates.c_str(),
                result->evidence.identifications.size(),goal->required_segments.size());
            previous_predicates=predicates;
          }
          if(complete || std::chrono::steady_clock::now()>=until) break;
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        RCLCPP_INFO(get_logger(),"[KERF LOCAL RESULT] inspection=%llu features=%zu/%zu complete=%d policy=per_identification through_thickness=NOT_ASSESSED",
            static_cast<unsigned long long>(inspection_id),result->evidence.identifications.size(),goal->required_segments.size(),int(complete));
      }
        support_collected=true;
      };

      for (const auto edge_id : route.edges) {
        const auto &edge = graph.edge(edge_id);
        if (edge.to == sink)
          continue;
        inspection_phase_.store(station_ids[edge.to] == no_capture ? "return_home_validation" : "station_validation");
        if (canceled()) {
          finish(Action::Result::CANCELLED, "Canceled");
          return;
        }
        // Do not execute a stale planned start after external robot movement.
        auto current = move_->getCurrentState(2.0);
        if (!current || current->distance(*states[edge.from], jmg) > 0.05) {
          finish(Action::Result::MOTION_FAILED, "Robot moved since route planning");
          return;
        }
        // Infer while still at the saved feature station. A recut result selects
        // the stationary endpoint only; the BT still plans and approves the recut.
        if(station_ids[edge.to]==no_capture && states[edge.to]->distance(*home,jmg)<0.005 &&
            captured_stations.size()==stations.size()) {
          collect_support();
          if(canceled()) {finish(Action::Result::CANCELLED,"Interrupted finalizing station evidence");return;}
          current=move_->getCurrentState(2.0);
          if(!current || current->distance(*states[edge.from],jmg)>0.05) {
            finish(Action::Result::MOTION_FAILED,"Robot moved while finalizing station evidence");return;
          }
          const auto pending=kerfMeasurementSummary(result->evidence);
          if(kerfMeasurementBlocksRecut(result->evidence)) {
            measurement_pending=true;
            RCLCPP_WARN(get_logger(),"[KERF MEASUREMENT PENDING] intervals={%s} destination=saved_inspection_station "
                "recut_candidates=withheld reason=insufficient_measured_coverage; completed laser counts retained for next inspection",pending.c_str());
            finish(Action::Result::ACQUISITION_FAILED,"Additional kerf evidence required at saved station; "
                "measurement_intervals={"+pending+"}; insufficient samples are not failed cutting; retry inspection to accumulate");
            return;
          }
          if(pending!="none")
            RCLCPP_INFO(get_logger(),"[KERF PARTIAL DECISION] recut_candidates={%s} measurement_intervals={%s} "
                "known_intervals_returned=1 pending_measurements_do_not_veto=1 recut_approval=required",
                kerfRecutSummary(result->evidence).c_str(),pending.c_str());
          if(return_station_for_recut_ && stations.size()==1 && goal->required_segments.size()==1 &&
              kerfStationRecutRequired(result->evidence)) {
            held_for_recut=true;final_endpoint=states[edge.from];
            RCLCPP_INFO(get_logger(),"[KERF RETURN] destination=saved_inspection_station feature=%s "
                "reason=recut_candidates policy=red_or_unknown_except_unassessed_endpoints recut_candidates={%s} "
                "recut_approval=required home_leg=skipped; BT recut planning not yet confirmed",
                goal->required_segments.front().c_str(),kerfRecutSummary(result->evidence).c_str());
            break;
          }
        }
        {
          planning_scene_monitor::LockedPlanningSceneRO locked(scene_monitor_);
          const auto validation=motion::workpieceTransitScene(
              reuse_station ? localCutScene(locked->diff(),goal->local_context) : locked->diff(),
              transit_options_.workpiece_clearance_m);
          if (!validation->isPathValid(plans.at(edge_id).start_state_, plans.at(edge_id).trajectory_,
                                   group_) || (reuse_station &&
              !motion::workpieceTransitScene(localCutScene(locked->diff(),CutLocalContext{}),
                  transit_options_.workpiece_clearance_m)->isPathValid(
                  plans.at(edge_id).start_state_,plans.at(edge_id).trajectory_,group_))) {
            finish(Action::Result::MOTION_FAILED,
                   "Inspection trajectory invalid in latest planning scene");
            return;
          }
        }
        if (canceled()) {
          finish(Action::Result::CANCELLED, "Canceled before inspection motion");
          return;
        }
        exception_code = Action::Result::MOTION_FAILED;
        inspection_phase_.store(station_ids[edge.to] == no_capture ? "return_home_motion" : "station_motion");
        if (current->distance(*states[edge.to],jmg)>0.005 && !executeInspectionMotion(plans.at(edge_id), canceled)) {
          finish(Action::Result::MOTION_FAILED, "Inspection motion failed");
          return;
        }
        if (station_ids[edge.to] == no_capture)
          continue;

        inspection_phase_.store("station_settling");
        if (!stability_->waitForStable(
                std::chrono::milliseconds(static_cast<int>(stability_timeout_ * 1000)), canceled)) {
          if (canceled()) {
            finish(Action::Result::CANCELLED, "Canceled while waiting for stability");
            return;
          }
          finish(Action::Result::STABILITY_TIMEOUT,
                 "Platform did not settle: " + stability_->reason());
          return;
        }

        ObservationCursor cursor(now().nanoseconds());
        auto last_sample_stamp = now();

        const auto index = station_ids[edge.to];

        exception_code = Action::Result::ACQUISITION_FAILED;

        const auto station_points_before = cloud.size();

        std::size_t relevant_points = 0;
        uint32_t sample = 0;
        uint32_t received = 0;
        uint32_t rejected = 0;

        // Like InspectProfile, retry spotty delivery until integration succeeds.
        // Here the requested integration count (not wall time) completes a station.
        while (sample < samples && rclcpp::ok() && !canceled()) {
          // Re-establish stability before accepting a new
          // observation if the platform is temporarily unsettled.
          if (!stability_->stable()) {
            if (!stability_->waitForStable(
                    std::chrono::milliseconds(static_cast<int64_t>(stability_timeout_ * 1000.0)),
                    canceled)) {
              finish(canceled() ? Action::Result::CANCELLED : Action::Result::STABILITY_TIMEOUT,
                     "Platform did not settle during acquisition: " + stability_->reason());

              return;
            }

            // Never reuse observations from before settling.
            cursor = ObservationCursor(now().nanoseconds());
          }

          const rclcpp::Time boundary(cursor.lowerBound(), get_clock()->get_clock_type());
          inspection_phase_.store("rgbd_acquisition");
          auto ob = acquireFresh(capture, boundary, canceled);
          if (!ob)
            break;
          ++received;
          if (canceled())
            break;
          if (!ob->rgb || !ob->depth_to_rgb || !ob->rgb_camera_info) {
            ++rejected;
            // A malformed cached observation must not be retried forever.
            (void)cursor.advance(ob->stamp.nanoseconds(), ob->stamp.nanoseconds(),
                                 ob->stamp.nanoseconds());
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[KERF RETRY] Incomplete RGB-D observation");
            continue;
          }
          const rclcpp::Time depth_stamp(ob->depth_to_rgb->header.stamp);
          const rclcpp::Time rgb_stamp(ob->rgb->header.stamp);
          const bool fresh = cursor.advance(ob->stamp.nanoseconds(), rgb_stamp.nanoseconds(),
                                            depth_stamp.nanoseconds());
          const double depth_skew = std::abs((depth_stamp - ob->stamp).seconds());
          const double rgb_depth_skew = std::abs((rgb_stamp - depth_stamp).seconds());
          if (!fresh || depth_skew > 0.03 || rgb_depth_skew > 0.03) {
            ++rejected;
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "[KERF RETRY] RGB-D timing: new_images=%d depth_skew=%.4f rgb_depth_skew=%.4f",
                int(fresh), depth_skew, rgb_depth_skew);
            continue;
          }
          if (!stability_->stable()) {
            ++rejected;
            cursor = ObservationCursor(now().nanoseconds());
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[KERF RETRY] Platform unstable at acquisition");
            continue;
          }

          // A changed optical frame or calibration is not
          // simply a dropped camera frame. The planned route
          // depends on the original camera calibration.
          if (ob->camera_pose.header.frame_id != frame_ ||
              ob->camera_pose.child_frame_id != optical_frame ||
              ob->rgb_camera_info->header.frame_id != optical_frame ||
              ob->rgb_camera_info->k != info.k || ob->rgb_camera_info->width != info.width ||
              ob->rgb_camera_info->height != info.height) {
            finish(Action::Result::REGISTRATION_FAILED,
                   "Optical frame or camera calibration changed");

            return;
          }

          const auto camera_pose = tf2::transformToEigen(ob->camera_pose);

          const Eigen::Isometry3d expected =
              states[edge.to]->getGlobalLinkTransform(camera_) * link_from_optical;

          if (!validRigidTransform(camera_pose)) {
            finish(Action::Result::REGISTRATION_FAILED, "Invalid measured optical transformation");
            return;
          }

          const double position_error = (camera_pose.translation() - expected.translation()).norm();

          const double angle_error =
              Eigen::AngleAxisd(expected.linear().transpose() * camera_pose.linear()).angle();

          const bool target_visible = seesTarget(camera_pose, stations[index].target);
          RCLCPP_INFO(get_logger(),
                      "[KERF REGISTRATION] station=%zu position_error_mm=%.3f angle_error_deg=%.3f "
                      "target_visible=%d observation_age_ms=%.1f",
                      index + 1, position_error * 1000.0, angle_error * 180.0 / 3.141592653589793,
                      int(target_visible), (now() - ob->stamp).seconds() * 1000.0);
          if (!std::isfinite(position_error) || !std::isfinite(angle_error) ||
              position_error > 0.02 || angle_error > 0.05 || !target_visible) {
            finish(Action::Result::REGISTRATION_FAILED,
                   "Measured optical view differs from plan: "
                   "position_m=" +
                       std::to_string(position_error) +
                       " angle_rad=" + std::to_string(angle_error));

            return;
          }
          inspection_phase_.store("point_processing");
          auto raw = kerfObservationCloud(*ob, range_);
          if (!raw || raw->empty()) {
            ++rejected;

            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[KERF RETRY] Empty valid depth cloud");

            continue;
          }

          if (canceled())
            break;

          for (auto point : raw->points) {
            const Eigen::Vector3d world = camera_pose * point.getVector3fMap().cast<double>();
            if (!motion::inKerfBand(cut_from_world * world, profile, band_, margin_))
              continue;
            if (cloud.size() >= 5000000) {
              finish(Action::Result::ACQUISITION_FAILED,
                     "Five million point budget exceeded; reduce samples or band width");
              return;
            }
            point.x = world.x();
            point.y = world.y();
            point.z = world.z();
            cloud.push_back(point);
          }
          inspection_phase_.store("evidence_processing");
          const auto evidence_before=result->evidence;
          KerfFrameDiagnostics diagnostic;diagnostic.limit=diagnostics_->limit();
          KerfTraceCallback ray_trace,dense_trace;
          if(diagnostics_->enabled()) {
            ray_trace=[&](const KerfRayTrace& ray){diagnostic.rays.push_back(ray);};
            dense_trace=[&](const KerfRayTrace& ray){diagnostic.addDense(ray);};
          }
          if (infer_evidence_)
            accumulateKerfEvidence(result->evidence, profile, *ob, world_from_cut, ray_config_,
                                   [&](const std::string &feature, double s, RayEvidence kind,
                                       double measured, double entry, double exit, bool within) {
                                     hb_robot_interfaces::msg::KerfRaySample ray;
                                     ray.header.frame_id = frame_;
                                     ray.header.stamp = ob->stamp;
                                     ray.cut_id = goal->cut_id;
                                     ray.feature_id = feature;
                                     ray.execution_version = goal->execution_version;
                                     ray.s = s;
                                     ray.classification = static_cast<uint8_t>(kind);
                                     ray.measured_distance = measured;
                                     ray.material_entry = entry;
                                     ray.material_exit = exit;
                                     ray.uncertainty = ray_config_.depth_uncertainty;
                                     ray.within_kerf = within;
                                     rays_pub_->publish(ray);
                                    },ray_trace);
          auto depth_profile = featureDepthProfile(profile, stations[index].feature, *ob,
              world_from_cut, ray_config_, band_, depth_pixel_stride_, result->evidence,dense_trace);
          depth_profile.cut_id=goal->cut_id;
          depth_profile.geometry_version=goal->geometry_version;
          depth_profile.pose_version=goal->pose_version;
          depth_profile.execution_version=goal->execution_version;
          relevant_points += std::count_if(depth_profile.measured_depth_m.begin(),
              depth_profile.measured_depth_m.end(), [](float d) {return std::isfinite(d);});
          inspection_phase_.store("observation_publication");
          publishInspectionData(depth_profile_pub_, depth_profile);
          result->evidence.header.stamp=ob->stamp;
          result->evidence.header.frame_id="workpiece";
          const auto diagnostic_started=std::chrono::steady_clock::now();
          diagnostics_->frame(profile,*ob,world_from_cut,result->evidence,evidence_before,diagnostic,
              index+1,sample+1,infer_evidence_,&projection);
          const double diagnostic_ms=std::chrono::duration<double,std::milli>(
              std::chrono::steady_clock::now()-diagnostic_started).count();
          if(diagnostic_ms>250)
            RCLCPP_WARN(get_logger(),"[KERF DIAGNOSTIC DELAY] elapsed_ms=%.1f station=%zu sample=%u",
                diagnostic_ms,index+1,sample+1);
          hb_robot_interfaces::msg::KerfObservation record;
          record.header.frame_id = frame_;
          record.header.stamp = ob->stamp;
          record.geometry_version = goal->geometry_version;
          record.pose_version = goal->pose_version;
          record.execution_version = goal->execution_version;
          record.cut_id = goal->cut_id;
          record.feature_name = stations[index].feature;
          record.viewpoint_index = index;
          record.cut_pose = goal->estimate.pose;
          record.local_context = goal->local_context;
          record.inspection_id=inspection_id;
          record.feature_start=depth_profile.start;record.feature_end=depth_profile.end;
          record.feature_inward=depth_profile.inward_normal;
          record.source_plan_id = goal->source_plan_id;
          record.source_execution_version = goal->source_execution_version;
          record.attempted_intervals = goal->attempted_intervals;
          record.camera_pose = ob->camera_pose;
          record.rgb = *ob->rgb;
          record.depth = *ob->depth_to_rgb;
          record.camera_info = *ob->rgb_camera_info;
          if(inference_) {
            inspection_phase_.store("local_inference");
            exception_code=Action::Result::ACQUISITION_FAILED;
            const auto began=std::chrono::steady_clock::now();
            const auto id=inference_->observe(record);
            if(canceled()) break; // Supervision remains independent during CPU work.
            updateSupport({id});
            auto& ids=result->evidence.identifications;
            auto previous=std::find_if(ids.begin(),ids.end(),[&](const auto& item){return item.feature_id==id.feature_id;});
            if(previous==ids.end()) ids.push_back(id);else *previous=id;
            diagnostics_->supportSnapshot(result->evidence);
            RCLCPP_INFO(get_logger(),"[KERF INFERENCE COMPLETE] feature=%s sample=%u/%u stamp=%d.%09u elapsed_ms=%.1f frames=%u result=%s transport=in_process",
                record.feature_name.c_str(),sample+1,static_cast<unsigned>(samples),record.header.stamp.sec,record.header.stamp.nanosec,
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count(),id.frames,id.identification.c_str());
          }
          // Optional diagnostic output cannot acknowledge, reject or stall inference.
          publishInspectionData(observation_pub_,record);
          auto feedback = std::make_shared<Action::Feedback>();
          feedback->current_viewpoint = result->viewpoints_captured;
          feedback->total_viewpoints = stations.size();
          feedback->feature_name = stations[index].feature;
          feedback->current_pose = tf2::toMsg(camera_pose);
          feedback->samples_acquired = sample + 1;
          handle->publish_feedback(feedback);

          last_sample_stamp = ob->stamp;
          ++sample;

          RCLCPP_INFO(get_logger(),
                      "[KERF SAMPLE] feature=%s station=%zu/%zu "
                      "accepted=%u/%u received=%u rejected=%u",
                      stations[index].feature.c_str(), index + 1, stations.size(), sample,
                      static_cast<unsigned>(samples), received, rejected);
        }

        if (canceled() || !rclcpp::ok()) {
          finish(Action::Result::CANCELLED, "Inspection interrupted during acquisition");

          return;
        }

        if (sample < samples) {
          finish(Action::Result::CANCELLED, "Station acquisition interrupted: integrated=" +
                 std::to_string(sample) + "/" + std::to_string(samples));
          return;
        }
        if (relevant_points < min_feature_points_)
          RCLCPP_WARN(get_logger(), "[KERF DENSITY] feature=%s integrated=%u/%u "
              "relevant_returns=%zu target=%zu; integrations complete, sparse bins remain unknown",
              stations[index].feature.c_str(), sample, static_cast<unsigned>(samples),
              relevant_points, min_feature_points_);

        if (!captured_stations.insert(index).second) {
          finish(Action::Result::ACQUISITION_FAILED, "Duplicate capture station in route");
          return;
        }
        ++result->viewpoints_captured;
        RCLCPP_INFO(get_logger(),
                    "[KERF CAPTURE] feature=%s station=%zu/%zu samples=%u added_points=%zu "
                    "total_points=%zu",
                    stations[index].feature.c_str(), index + 1, stations.size(), samples,
                    cloud.size() - station_points_before, cloud.size());
        sensor_msgs::msg::PointCloud2 msg;
        inspection_phase_.store("cloud_publication");
        pcl::toROSMsg(cloud, msg);
        msg.header.frame_id = frame_;
        msg.header.stamp = last_sample_stamp;
        publishInspectionData(cloud_pub_, msg);
        const auto sweep=laser_sweeps.find(edge.to);
        if(sweep!=laser_sweeps.end()) {
          exception_code=Action::Result::MOTION_FAILED;
          LaserLineBins accumulated(result->evidence.segments,stations[index].feature,laser_config_);
          hb_robot_interfaces::msg::KerfLaserProfile profile;
          for(size_t pass=1;pass<=laser_measurement_passes_;++pass) {
            profile=executeLaserSweep(sweep->second,*goal,stations[index].feature,result->evidence,
                canceled,inspection_id,accumulated,profile);
            auto pass_evidence=result->evidence;pass_evidence.use_kerf_support=kerf_support_policy_;
            pass_evidence.required_segments={stations[index].feature};
            pass_evidence.identifications.clear();
            const auto it=support_results_.find({inspection_id,stations[index].feature});
            if(it!=support_results_.end()) pass_evidence.identifications.push_back(it->second);
            const auto pending=kerfMeasurementIntervals(pass_evidence,true);
            const bool repeat=!pending.empty() && pass<laser_measurement_passes_;
            RCLCPP_INFO(get_logger(),"[KERF LASER PASS] feature=%s pass=%zu/%zu cumulative_readings=%u "
                "pending_gap_intervals=%zu repeat=%d route=reuse_approved_station_round_trip",
                stations[index].feature.c_str(),pass,laser_measurement_passes_,profile.received_readings,pending.size(),int(repeat));
            if(!repeat) break;
          }
          result->laser_profiles.push_back(std::move(profile));
        }
      }
      if (canceled()) {
        finish(Action::Result::CANCELLED, "Canceled");
        return;
      }
      inspection_phase_.store(held_for_recut?"station_confirmation":"home_confirmation");
      if (!stability_->waitForStable(
              std::chrono::milliseconds(static_cast<int64_t>(stability_timeout_ * 1000.0)), canceled)) {
        finish(canceled() ? Action::Result::CANCELLED : Action::Result::STABILITY_TIMEOUT,
               "Platform not stable at inspection endpoint");
        return;
      }
      auto final_state = move_->getCurrentState(2.0);
      if (!final_state || final_state->distance(*final_endpoint, jmg) > 0.05) {
        finish(Action::Result::MOTION_FAILED, held_for_recut?"Saved inspection station not confirmed":"Return to home state not confirmed: " + inspection_home_state_);
        return;
      }
      if (result->viewpoints_captured != result->viewpoints_requested) {
        finish(Action::Result::ACQUISITION_FAILED, "Not all required stations were captured");
        return;
      }
      if (cloud.empty()) {
        finish(Action::Result::ACQUISITION_FAILED,
               "No measured points in kerf band; missing depth is not free space");
        return;
      }
      if(!support_collected) collect_support();
      if(canceled()) {finish(Action::Result::CANCELLED,"Interrupted while finalizing local evidence");return;}
      const auto remaining_measurements=kerfMeasurementSummary(result->evidence);
      if(kerfMeasurementBlocksRecut(result->evidence)) {
        measurement_pending=true;
        finish(Action::Result::ACQUISITION_FAILED,"Additional kerf evidence required; measurement_intervals={"+
            remaining_measurements+"}; completed counts retained; retry inspection to accumulate");return;
      }
      finish(Action::Result::SUCCESS,
             held_for_recut?"Inspection complete at saved feature station; recut required, separate recut approval remains mandatory":
             measurement_strategy_=="laser_line"?
             "Post-cut RGB-D and laser acquisition complete; laser gaps do not verify cut-through":infer_evidence_?
             "Post-cut acquisition complete; geometric bins computed, final verdict belongs to BT evidence evaluation":
             "Post-cut acquisition complete; geometric inference disabled, all bins remain unknown");
    } catch (const motion::PlanningInterrupted& e) {
      finish(canceled() ? Action::Result::CANCELLED : Action::Result::PLANNING_FAILED, e.what());
    } catch (const std::exception &e) {
      finish(exception_code, e.what());
    }
  }
  SchedulingStats timing_;
  std::unique_ptr<IsolatedCallbackNode> supervision_receiver_;
  std::atomic<const char*> inspection_phase_{"idle"};
  rclcpp::CallbackGroup::SharedPtr supervision_callbacks_;
  rclcpp::Publisher<hb_robot_interfaces::msg::SchedulingDiagnostics>::SharedPtr timing_pub_;
  rclcpp::TimerBase::SharedPtr timing_timer_;
  std::atomic<bool> finishing_{false}, stop_pending_{false}, stop_worker_exit_{false};
  std::thread stop_worker_;
  std::mutex stop_wait_mutex_;
  std::condition_variable stop_cv_;
  bool center_only_ = true;
  std::string measurement_strategy_;
  bool laser_mount_calibrated_=false;
  LaserLineConfig laser_config_;
  size_t laser_measurement_passes_=2;
  std::unique_ptr<LaserLineReceiver> laser_receiver_;
  rclcpp::Publisher<hb_robot_interfaces::msg::KerfLaserSample>::SharedPtr laser_sample_pub_;
  rclcpp::Publisher<hb_robot_interfaces::msg::KerfLaserProfile>::SharedPtr laser_profile_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr laser_markers_pub_;
  std::size_t min_capture_frames_, min_feature_points_, depth_pixel_stride_;
  std::mutex state_mutex_;
  std::mutex motion_command_mutex_;
  bool interrupted_ = false;   // state_mutex_
  bool motion_active_ = false; // state_mutex_, including execute() goal-response wait
  double cut_station_radius_ = 1.0;
  std::string interruption_reason_;
  std::atomic<bool> shutting_down_{false};


  rclcpp::Publisher<hb_robot_interfaces::msg::KerfDepthProfile>::SharedPtr depth_profile_pub_;
  bool kerf_support_policy_=true;
  double support_wait_s_=30.;
  bool return_station_for_recut_=true;
  std::unique_ptr<KerfInProcess> inference_;
  std::unique_ptr<InspectionOutputQueue> diagnostic_output_;
  std::unique_ptr<IsolatedCallbackNode> process_receiver_;
  std::map<std::pair<uint64_t,std::string>,hb_robot_interfaces::msg::KerfIdentification> support_results_;
  rclcpp::Subscription<hb_robot_interfaces::msg::KerfProcessHistory>::SharedPtr process_sub_;
  std::unique_ptr<KerfDiagnostics> diagnostics_;
  rclcpp::Publisher<hb_robot_interfaces::msg::KerfRaySample>::SharedPtr rays_pub_;
  rclcpp::Service<hb_robot_interfaces::srv::EvaluateKerf>::SharedPtr evaluate_service_;
  rclcpp::Service<hb_robot_interfaces::srv::GetCutDefinition>::SharedPtr definition_service_;
  rclcpp::Service<hb_robot_interfaces::srv::ReplayKerf>::SharedPtr replay_service_;
  rclcpp::TimerBase::SharedPtr platform_timer_;
  std::string group_, camera_, frame_, rgbd_topic_, inspection_home_state_;
  double spacing_, standoff_, band_, margin_, range_, timeout_, stability_timeout_,
      planning_timeout_;
  std::size_t max_view_solutions_;
  std::size_t seed_trials_;
  InspectionViewPolicy view_policy_;
  double local_seed_radius_,local_consistency_,station_joint_step_,local_transit_budget_;
  double transit_budget_ = 15.0;
  std::vector<std::string> direction_seed_names_;
  std::mutex seed_mutex_;
  std::deque<hb_robot_interfaces::msg::CutAxisTrajectory::ConstSharedPtr> axis_paths_;
  rclcpp::Subscription<hb_robot_interfaces::msg::CutAxisTrajectory>::SharedPtr axis_trajectory_sub_;
  hb_robot_interfaces::msg::CutInspectionSeeds::ConstSharedPtr cut_seeds_;
  rclcpp::Subscription<hb_robot_interfaces::msg::CutInspectionSeeds>::SharedPtr cut_seeds_sub_;
  motion::ExplorationRequest view_request_;
  motion::TransitPlannerOptions transit_options_;
  planning_scene_monitor::PlanningSceneMonitorPtr scene_monitor_;
  std::unique_ptr<PrivateScenePlanner> private_planner_;
  std::set<std::string> announced_pipelines_;
  bool preview_, infer_evidence_;
  double planning_time_ = 5.0;
  bool require_plan_approval_ = true, skip_motion_ = false;
  std::mutex approval_mutex_;
  std::condition_variable approval_cv_;
  bool approval_pending_ = false, approval_decided_ = false, motion_approved_ = false;
  std::string approval_description_;
  rclcpp::Service<hb_robot_interfaces::srv::ApproveMotion>::SharedPtr approval_service_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_traj_pub_, route_traj_pub_;
  KerfRayConfig ray_config_;
  std::mutex laser_route_mutex_;
  std::deque<hb_robot_interfaces::msg::InspectionLaserRoute::ConstSharedPtr> laser_routes_;
  rclcpp::Subscription<hb_robot_interfaces::msg::InspectionLaserRoute>::SharedPtr laser_route_sub_;
  std::atomic<bool> busy_{false};
  std::thread worker_;
  std::unique_ptr<MoveGroup> move_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<hb_robot_skills::PlatformSupervisionClient> stability_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::unique_ptr<hb_perception::CroppedRGBDAcquisition> rgbd_acquisition_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr poses_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr link_poses_pub_;
  rclcpp::Publisher<hb_robot_interfaces::msg::KerfObservation>::SharedPtr observation_pub_;
};
} // namespace hb_robot_skills
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hb_robot_skills::InspectCutServer>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(node);
  std::thread spin([&] { executor.spin(); });
  try {
    node->initialize();
    spin.join();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    if (spin.joinable())
      spin.join();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
