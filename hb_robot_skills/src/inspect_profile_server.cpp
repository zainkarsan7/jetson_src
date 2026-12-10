#include "hb_robot_skills/scoped_rgbd_reception.hpp"
#include "hb_robot_skills/inspection_home.hpp"
#include "hb_robot_skills/motion/profile_view_policy.hpp"
#include "hb_robot_perception/profile_selection.hpp"
#include <sstream>

#include "hb_robot_skills/inspect_profile_server.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>

#include <moveit/robot_state/conversions.h>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include "hb_robot_skills/motion/transit_planner.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace hb_robot_skills {

using namespace std::chrono_literals;

namespace {

using CollisionObject =
    moveit_msgs::msg::CollisionObject;

using Cloud =
    pcl::PointCloud<pcl::PointXYZRGB>;

bool finiteRigid(const Eigen::Isometry3d& pose)
{
    if (!pose.matrix().allFinite())
        return false;

    const auto& r = pose.linear();

    return std::abs(r.determinant() - 1.0) < 1e-4 &&
           (r.transpose() * r).isApprox(
               Eigen::Matrix3d::Identity(), 1e-4);
}

bool matchingPose(
    const Eigen::Isometry3d& a,
    const Eigen::Isometry3d& b)
{
    return finiteRigid(a) &&
           finiteRigid(b) &&
           (a.translation() -
            b.translation()).norm() <= 1e-4 &&
           (a.linear() - b.linear()).norm() <= 1e-4;
}

}  // namespace

InspectProfileServer::InspectProfileServer(
    const rclcpp::NodeOptions& options)
    : Node("inspect_profile_server", options),
      scene_model_(
          std::make_shared<hb_perception::SceneModel>())
{
    planning_group_ =
        declare_parameter<std::string>(
            "planning_group", "manipulator");
    inspection_home_state_ = inspectionHomeParameter(*this);

    camera_link_ =
        declare_parameter<std::string>(
            "camera_link", "camera_visor");

    planning_time_ =
        declare_parameter<double>(
            "planning_time", 5.0);

    scene_update_policy_.attempts=declare_parameter<int>("scene_update_attempts",3);
    const double scene_reply_s=declare_parameter<double>("scene_update_reply_timeout_s",3.0);
    if(scene_update_policy_.attempts<1 || !std::isfinite(scene_reply_s) || scene_reply_s<0.05)
        throw std::invalid_argument("Invalid scene update retry budget");
    scene_update_policy_.reply_timeout=std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(scene_reply_s));
    planning_reply_policy_.attempts=declare_parameter<int>("planning_request_attempts",3);
    planning_reply_policy_.result_queries=declare_parameter<int>("planning_result_queries",3);
    const double planning_reply_s=declare_parameter<double>("planning_reply_timeout_s",3.0);
    if(planning_reply_policy_.attempts<1 || planning_reply_policy_.result_queries<1 ||
        !std::isfinite(planning_reply_s) || planning_reply_s<0.05)
        throw std::invalid_argument("Invalid planning request retry budget");
    planning_reply_policy_.reply_timeout=std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(planning_reply_s));

    stability_timeout_ =
        declare_parameter<double>(
            "stability_timeout", 5.0);

    skip_motion_ =
        declare_parameter<bool>(
            "skip_inspection_motion", true);

    require_plan_approval_ =
        declare_parameter<bool>(
            "require_plan_approval", true);

    rgb_topic_ =
        declare_parameter<std::string>(
            "perception_rgb_topic",
            "/k4a/rgb/image_raw");

    depth_topic_ =
        declare_parameter<std::string>(
            "perception_depth_topic",
            "/k4a/depth_to_rgb/image_raw");

    rgbd_topic_ =
    declare_parameter<std::string>(
        "perception_rgbd_topic",
        "/k4a/rgbd");

    camera_info_topic_ =
        declare_parameter<std::string>(
            "perception_camera_info_topic",
            "/k4a/depth_to_rgb/camera_info");

    scene_frame_ =
        declare_parameter<std::string>(
            "scene_base_frame", "world");

    acquisition_timeout_ =
        declare_parameter<double>(
            "acquisition_timeout", 5.0);

    get_env_collision_objects_ = declare_parameter("get_env_collision_objects", false);
    environment_capture_timeout_ = declare_parameter("environment_capture_timeout_s", 120.0);
    if (!std::isfinite(environment_capture_timeout_) || environment_capture_timeout_ <= 0.0)
        throw std::invalid_argument("environment_capture_timeout_s must be positive and finite");

    commit_timeout_ =
        declare_parameter<double>(
            "workpiece_commit_timeout", 10.0);

    workpiece_collision_extension_m_ =
        declare_parameter<double>("workpiece_collision_extension_m", 0.02);
    if (!std::isfinite(workpiece_collision_extension_m_) ||
        workpiece_collision_extension_m_ < 0.0)
        throw std::invalid_argument("workpiece_collision_extension_m must be finite and nonnegative");
    RCLCPP_INFO(get_logger(),
        "[WORKPIECE COLLISION CONFIG] extension_each_end_m=%.3f axis=member_Z; collision mesh only, measured cloud and cut endpoints unchanged",
        workpiece_collision_extension_m_);

    rms_target_ =
        declare_parameter<double>(
            "rms_target", 0.004);

    inlier_fraction_target_ =
        declare_parameter<double>(
            "inlier_fraction_target", 0.6);

    coverage_target_ =
        declare_parameter<double>(
            "coverage_target", 0.4);

    exploration_weight_ =
        declare_parameter<double>(
            "exploration_weight_", 100.0);

    motion_weight_ =
        declare_parameter<double>(
            "motion_weight_", 0.5);

    inspection_pos_tol_ =
        declare_parameter<double>(
            "inspection_pos_tol", 0.03);
    const auto legacy_ang_tol = declare_parameter<double>("inspection_ang_tol_", 0.1);
    inspection_ang_tol_ = declare_parameter<double>("inspection_ang_tol", legacy_ang_tol);
    min_distinct_views_ = declare_parameter<int>("profile_min_distinct_views", 3);
    min_model_margin_m_ = declare_parameter<double>("profile_min_model_margin_m", 0.00075);
    min_model_relative_margin_ = declare_parameter<double>("profile_min_model_relative_margin", 0.15);
    expected_profile_ = declare_parameter<std::string>("expected_profile", "");
    integration_config_.fusion_voxel_m=declare_parameter<double>("registration.fusion_voxel_m",0.0025);
    integration_config_.registration_voxel_m=declare_parameter<double>("registration.icp_voxel_m",0.005);
    auto& registration=integration_config_.registration;
    registration.max_correspondence_m=declare_parameter<double>("registration.max_correspondence_m",0.025);
    // Preserve the deployed correction envelope during this diagnostic trial.
    // Large corrections are reported, not newly rejected.
    registration.max_translation_m=declare_parameter<double>("registration.max_translation_m",1.02);
    registration.max_rotation_rad=declare_parameter<double>("registration.max_rotation_rad",1.035);
    registration.max_fitness_m2=declare_parameter<double>("registration.max_fitness_m2",1.000025);
    registration_debug_clouds_=declare_parameter<bool>("registration.publish_debug_clouds",true);
    registration_debug_max_points_=declare_parameter<int>("registration.debug_max_points",12000);
    fit_config_.offsets_m=declare_parameter<std::vector<double>>("profile_fit.section_offsets_m",{-0.06,-0.03,0.0,0.03,0.06});
    fit_config_.thickness_m=declare_parameter<double>("profile_fit.section_thickness_m",0.015);
    fit_config_.voxel_m=declare_parameter<double>("profile_fit.section_voxel_m",0.002);
    fit_config_.max_points_per_section=declare_parameter<int>("profile_fit.max_points_per_section",240);
    fit_config_.target_sections=declare_parameter<int>("profile_fit.target_sections",3);
    fit_config_.coarse_points_per_section=declare_parameter<int>("profile_fit.coarse_points_per_section",48);
    fit_config_.refine_top_n=declare_parameter<int>("profile_fit.refine_top_n",5);
    candidate_retention_fraction_=declare_parameter<double>("profile_fit.candidate_retention_fraction",1.0);
    candidate_retention_minimum_=declare_parameter<int>("profile_fit.candidate_retention_minimum",2);
    if (fit_config_.coarse_points_per_section<0 || fit_config_.refine_top_n<0 ||
        (fit_config_.coarse_points_per_section>0 &&
         (fit_config_.coarse_points_per_section<fit_config_.min_points_per_section ||
          fit_config_.coarse_points_per_section>fit_config_.max_points_per_section)) ||
        !std::isfinite(candidate_retention_fraction_) || candidate_retention_fraction_<=0 ||
        candidate_retention_fraction_>1 || candidate_retention_minimum_<2)
        throw std::invalid_argument("Invalid profile search: coarse points must be 0 or min..max section points; refine_top_n>=0; retention fraction in (0,1], minimum>=2");
    fit_config_.agreement_translation_m=declare_parameter<double>("profile_fit.agreement_translation_m",0.006);
    fit_config_.agreement_rotation_rad=declare_parameter<double>("profile_fit.agreement_rotation_rad",0.052359878);
    hb_perception::ProfileMatcher::Parameters fit_parameters;
    fit_parameters.section_voxel_m=fit_config_.voxel_m;
    fit_parameters.normal_weight_m=declare_parameter<double>("profile_fit.normal_weight_m",0.02);
    fit_parameters.visibility_aware=declare_parameter<bool>("profile_fit.visibility_aware",true);
    clustering_config_.enabled=declare_parameter<bool>("profile_clustering.enabled",true);
    clustering_config_.connection_scale=declare_parameter<double>("profile_clustering.connection_scale",0.5);
    clustering_config_.minimum_added_support=inlier_fraction_target_;
    clustering_config_.seed_rms_allowance_m=rms_target_;
    clustering_config_.normal_weight_m=fit_parameters.normal_weight_m;
    if (!std::isfinite(clustering_config_.connection_scale) || clustering_config_.connection_scale<0)
        throw std::invalid_argument("profile_clustering.connection_scale must be finite and nonnegative");
    for (double value:{double(integration_config_.fusion_voxel_m),double(integration_config_.registration_voxel_m),
        registration.max_correspondence_m,registration.max_translation_m,registration.max_rotation_rad,
        registration.max_fitness_m2,fit_config_.thickness_m,fit_config_.voxel_m,
        fit_config_.agreement_translation_m,fit_config_.agreement_rotation_rad})
        if (!std::isfinite(value) || value<=0) throw std::invalid_argument("Invalid profile registration/fitting parameter");
    if (fit_config_.offsets_m.empty() || fit_config_.offsets_m.size()>9 || fit_config_.target_sections<1 ||
        fit_config_.target_sections>int(fit_config_.offsets_m.size()) || fit_config_.max_points_per_section<12 ||
        fit_config_.max_points_per_section>1000 || registration_debug_max_points_<100 ||
        registration_debug_max_points_>100000 || !std::isfinite(fit_parameters.normal_weight_m) || fit_parameters.normal_weight_m<0)
        throw std::invalid_argument("Invalid profile diagnostic/fitting workload bounds");
    for (double offset:fit_config_.offsets_m)
        if (!std::isfinite(offset) || std::abs(offset)>0.5) throw std::invalid_argument("Invalid section offset");
    matcher_=hb_perception::ProfileMatcher(fit_parameters);
    scene_model_=std::make_shared<hb_perception::SceneModel>(integration_config_);
    const auto debug_qos=rclcpp::QoS(1).best_effort().transient_local();
    original_cluster_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/clustering/original",debug_qos);
    selected_cluster_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/clustering/selected",debug_qos);
    cluster_comparison_pub_=create_publisher<std_msgs::msg::String>("/profile_inspection/clustering/comparison",debug_qos);
    raw_projection_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/registration/raw_projection",debug_qos);
    icp_input_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/registration/icp_input",debug_qos);
    registered_cloud_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/registration/registered",debug_qos);
    registration_target_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/profile_inspection/registration/target",debug_qos);
    fit_surface_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/profile_inspection/fit_surfaces",debug_qos);
    const auto families = declare_parameter<std::vector<std::string>>("profile_families", {"IPN"});
    const auto names = declare_parameter<std::vector<std::string>>("profile_names", std::vector<std::string>{});
    matching_profiles_ = hb_perception::ProfileLibrary::select(families, names, expected_profile_);
    active_profiles_=matching_profiles_;
    RCLCPP_INFO(get_logger(),"[PROFILE SEARCH CONFIG] coarse_points_per_section=%d refine_top_n=%d retention_fraction=%.3f retention_minimum=%d; no error-budget pruning; retention resets per goal",
        fit_config_.coarse_points_per_section,fit_config_.refine_top_n,
        candidate_retention_fraction_,candidate_retention_minimum_);
    std::ostringstream candidates;
    for (const auto& profile : matching_profiles_) {
        if (candidates.tellp() > 0) candidates << ",";
        candidates << profile.name;
    }
    RCLCPP_INFO(get_logger(), "[PROFILE LIBRARY] candidates=%zu names=[%s] expected_profile='%s'",
                matching_profiles_.size(), candidates.str().c_str(), expected_profile_.c_str());
    nbv_policy_.max_orbit_rad = declare_parameter<double>("nbv.max_orbit_rad", 0.5235987756);
    nbv_policy_.min_view_separation_rad = declare_parameter<double>("nbv.min_view_separation_rad", 0.2617993878);
    nbv_policy_.max_home_distance_m = declare_parameter<double>("nbv.max_home_distance_m", 0.35);
    nbv_policy_.sample_home_distance = declare_parameter<bool>("nbv.sample_home_distance", false);
    nbv_policy_.max_home_joint_delta = declare_parameter<double>("nbv.max_home_joint_delta_rad", 1.2);
    nbv_policy_.max_home_joint_total = declare_parameter<double>("nbv.max_home_joint_total_rad", 3.0);
    nbv_policy_.max_step_joint_delta = declare_parameter<double>("nbv.max_step_joint_delta_rad", 1.0);
    nbv_policy_.max_step_joint_total = declare_parameter<double>("nbv.max_step_joint_total_rad", 3.0);
    nbv_policy_.diversity_weight = declare_parameter<double>("nbv.diversity_weight", 8.0);
    nbv_policy_.horizontal_fov_rad = declare_parameter<double>("nbv.horizontal_fov_rad",1.3962634016);
    nbv_policy_.vertical_fov_rad = declare_parameter<double>("nbv.vertical_fov_rad",1.0471975512);
    nbv_policy_.novelty_angle_rad = declare_parameter<double>("nbv.novelty_angle_rad",0.5235987756);
    nbv_policy_.min_information_gain = declare_parameter<double>("nbv.min_information_gain",0.01);
    nbv_policy_.roll_tol = declare_parameter<double>("nbv.roll_tolerance_rad", 0.35);
    for (const double v : {min_model_margin_m_,min_model_relative_margin_,
            nbv_policy_.max_orbit_rad,nbv_policy_.min_view_separation_rad,nbv_policy_.max_home_distance_m,
            nbv_policy_.max_home_joint_delta,nbv_policy_.max_home_joint_total,
            nbv_policy_.max_step_joint_delta,nbv_policy_.max_step_joint_total,nbv_policy_.roll_tol,
            nbv_policy_.horizontal_fov_rad,nbv_policy_.vertical_fov_rad,nbv_policy_.novelty_angle_rad,
            nbv_policy_.min_information_gain})
        if (!std::isfinite(v) || v<=0) throw std::invalid_argument("Profile/NBV bounds must be finite and positive");
    if (min_distinct_views_<1 || nbv_policy_.max_orbit_rad>=M_PI/2 ||
        nbv_policy_.min_view_separation_rad>nbv_policy_.max_orbit_rad ||
        nbv_policy_.roll_tol>M_PI/2 || min_model_relative_margin_>1 ||
        nbv_policy_.horizontal_fov_rad>=M_PI || nbv_policy_.vertical_fov_rad>=M_PI ||
        nbv_policy_.novelty_angle_rad>M_PI || nbv_policy_.min_information_gain>1 ||
        !std::isfinite(nbv_policy_.diversity_weight) || nbv_policy_.diversity_weight<0)
        throw std::invalid_argument("Invalid profile view policy");
    selection_pub_=create_publisher<std_msgs::msg::String>("/profile_inspection/selection",rclcpp::QoS(1).transient_local());


    if (planning_time_ <= 0.0 ||
        stability_timeout_ <= 0.0 ||
        acquisition_timeout_ <= 0.0 ||
        commit_timeout_ <= 0.0)
    {
        throw std::invalid_argument(
            "Inspection timeouts must be positive");
    }
}

InspectProfileServer::~InspectProfileServer()
{
    if (move_group_ && motion_active_.load())
        move_group_->stop();

    approval_cv_.notify_all();

    if (worker_.joinable())
        worker_.join();
}

void InspectProfileServer::initialize()
{
    scene_update_=std::make_unique<ProfileSceneUpdate>(*this);
    planning_client_=std::make_unique<ProfilePlanningClient>(*this);
    RCLCPP_INFO(get_logger(), "[PROFILE PLAN CONFIG] isolated_context=1 attempts=%d result_queries=%d reply_timeout_ms=%lld plan_only=1",
        planning_reply_policy_.attempts, planning_reply_policy_.result_queries,
        static_cast<long long>(planning_reply_policy_.reply_timeout.count()));
    move_group_ =
        std::make_unique<
            moveit::planning_interface::MoveGroupInterface>(
            shared_from_this(),
            planning_group_);

    validateInspectionHome(move_group_->getRobotModel(), planning_group_, inspection_home_state_);
    move_group_->setPlanningTime(planning_time_);

    nbv_planner_ =
        std::make_unique<motion::NBVPlanner>(
            move_group_->getRobotModel(),
            planning_group_,
            camera_link_);

    planning_scene_monitor_ =
        std::make_shared<
            planning_scene_monitor::PlanningSceneMonitor>(
            shared_from_this(),
            "robot_description");

    if (!planning_scene_monitor_->getPlanningScene())
        throw std::runtime_error(
            "Planning scene monitor unavailable");

    planning_scene_monitor_->startSceneMonitor(
        "/monitored_planning_scene");

    planning_scene_monitor_->startWorldGeometryMonitor();
    planning_scene_monitor_->startStateMonitor();

    tf_buffer_ =
        std::make_unique<tf2_ros::Buffer>(
            get_clock());

    tf_listener_ =
        std::make_unique<tf2_ros::TransformListener>(
            *tf_buffer_);

    // Image subscription is created by execute() only while a goal is active.
    RCLCPP_INFO(get_logger(), "[PROFILE RGBD] reception=idle topic=%s; no image subscription until an inspection goal", rgbd_topic_.c_str());

    platform_supervision_ =
        std::make_unique<PlatformSupervisionClient>(
            *this);

    commit_client_ =
        create_client<CommitWorkpiece>(
            "/task_state/commit_workpiece");
    environment_client_ = create_client<hb_robot_interfaces::srv::CaptureCutEnvironment>(
        "/capture_profile_environment");

    const auto qos =
        rclcpp::QoS(1).reliable().transient_local();

    display_traj_pub_ =
        create_publisher<
            moveit_msgs::msg::DisplayTrajectory>(
            "/display_planned_path", 10);

    scene_cloud_pub_ =
        create_publisher<
            sensor_msgs::msg::PointCloud2>(
            "/profile_inspection/scene_cloud", qos);

    profile_marker_pub_ =
        create_publisher<
            visualization_msgs::msg::MarkerArray>(
            "/profile_inspection/matches", qos);

    coverage_marker_pub_ =
        create_publisher<
            visualization_msgs::msg::MarkerArray>(
            "/profile_inspection/coverage", qos);

    camera_pose_pub_ =
        create_publisher<
            visualization_msgs::msg::MarkerArray>(
            "/profile_inspection/camera_poses", qos);

    // Provisional diagnostic estimates only.
    profile_estimate_pub_ =
        create_publisher<
            hb_robot_interfaces::msg::ProfileEstimate>(
            "/profile_inspection/estimate", qos);

    candidate_evaluations_pub_=create_publisher<hb_robot_interfaces::msg::ProfileCandidateEvaluations>(
        "/profile_inspection/candidate_evaluations",rclcpp::QoS(10).best_effort().transient_local());

    rms_pub_ =
        create_publisher<std_msgs::msg::Float64>(
            "/profile_inspection/metrics/rms_mm", 10);

    inlier_pub_ =
        create_publisher<std_msgs::msg::Float64>(
            "/profile_inspection/metrics/inlier_fraction",
            10);

    coverage_pub_ =
        create_publisher<std_msgs::msg::Float64>(
            "/profile_inspection/metrics/coverage",
            10);

    action_server_ =
        rclcpp_action::create_server<InspectProfile>(
            shared_from_this(),
            "inspect_profile",
            std::bind(
                &InspectProfileServer::handleGoal,
                this,
                std::placeholders::_1,
                std::placeholders::_2),
            std::bind(
                &InspectProfileServer::handleCancel,
                this,
                std::placeholders::_1),
            std::bind(
                &InspectProfileServer::handleAccepted,
                this,
                std::placeholders::_1));

    approval_service_ =
        create_service<
            hb_robot_interfaces::srv::ApproveMotion>(
            "approve_profile_motion",
            std::bind(
                &InspectProfileServer::handleApproval,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

    

    RCLCPP_INFO(
        get_logger(),
        "InspectProfile ready; commit service: "
        "/task_state/commit_workpiece");
}

rclcpp_action::GoalResponse
InspectProfileServer::handleGoal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const InspectProfile::Goal> goal)
{
    if (goal->max_views == 0 ||
        goal->samples_per_view == 0 ||
        !std::isfinite(goal->depth_range) ||
        !std::isfinite(goal->camera_standoff) ||
        goal->depth_range <= 0.0 ||
        goal->camera_standoff <= 0.0)
    {
        return rclcpp_action::GoalResponse::REJECT;
    }

    bool expected = false;

    if (!busy_.compare_exchange_strong(
            expected, true))
    {
        return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::
        ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
InspectProfileServer::handleCancel(
    const std::shared_ptr<GoalHandle>)
{
    {
        std::lock_guard<std::mutex> lock(approval_mutex_);
        approval_.clear();
    }
    RCLCPP_INFO(get_logger(), "[PROFILE CANCEL] accepted motion_active=%d; planning reply waits observe cancellation",
        motion_active_.load());
    if (move_group_ && motion_active_.load())
        move_group_->stop();

    approval_cv_.notify_all();

    return rclcpp_action::CancelResponse::ACCEPT;
}

void InspectProfileServer::handleAccepted(
    const std::shared_ptr<GoalHandle> handle)
{
    if (worker_.joinable())
        worker_.join();

    worker_ = std::thread(
        [this, handle]()
        {
            try
            {
                execute(handle);
            }
            catch (const std::exception& e)
            {
                auto result =
                    std::make_shared<
                        InspectProfile::Result>();

                result->success = false;
                result->result_code =
                    InspectProfile::Result::
                        PLANNING_FAILED;

                result->message =
                    std::string("Inspection exception: ") +
                    e.what();

                if (handle->is_canceling())
                    handle->canceled(result);
                else
                    handle->abort(result);
            }

            busy_.store(false);
        });
}

void InspectProfileServer::handleApproval(
    const std::shared_ptr<
        hb_robot_interfaces::srv::ApproveMotion::Request>
        request,
    std::shared_ptr<
        hb_robot_interfaces::srv::ApproveMotion::Response>
        response)
{
    {
        std::lock_guard<std::mutex> lock(
            approval_mutex_);

        if (!approval_.request(request->approve)) {
            response->accepted = false;
            response->message = "No inspection motion is awaiting approval; wait for the planned trajectory";
            RCLCPP_WARN(get_logger(), "[PROFILE APPROVAL] rejected predicate=no_pending_plan; request not queued");
            return;
        }
    }

    response->accepted = true;

    response->message =
        request->approve
            ? "Motion approved"
            : "Motion rejected";

    approval_cv_.notify_all();
}

InspectProfileServer::MotionOutcome
InspectProfileServer::executeApprovedPlan(
    const moveit::core::RobotState& start,
    const moveit::planning_interface::
        MoveGroupInterface::Plan& plan,
    const std::shared_ptr<GoalHandle>& handle,
    const std::string& description)
{
    if (handle->is_canceling())
        return MotionOutcome::CANCELED;

    moveit_msgs::msg::DisplayTrajectory display;

    display.model_id =
        move_group_->getRobotModel()->getName();

    moveit::core::robotStateToRobotStateMsg(
        start,
        display.trajectory_start);

    display.trajectory.push_back(
        plan.trajectory_);

    display_traj_pub_->publish(display);

    if (skip_motion_)
    {
        RCLCPP_INFO(
            get_logger(),
            "Preview only: %s",
            description.c_str());

        return MotionOutcome::REJECTED;
    }

    if (require_plan_approval_)
    {
        {
            std::lock_guard<std::mutex> lock(
                approval_mutex_);

            approval_.present();
        }

        RCLCPP_INFO(
            get_logger(),
            "Awaiting inspection motion approval: %s",
            description.c_str());

        std::unique_lock<std::mutex> lock(
            approval_mutex_);

        // rclcpp_action sets CANCELING after handleCancel returns. A timed wake
        // avoids losing its earlier notification before that state transition.
        while (!approval_.decision.has_value() && !handle->is_canceling() && rclcpp::ok())
            approval_cv_.wait_for(lock, 50ms);

        const bool rejected = approval_.decision.has_value() && !*approval_.decision;
        approval_.clear();
        if (handle->is_canceling())
            return MotionOutcome::CANCELED;

        if (!rclcpp::ok())
            return MotionOutcome::FAILED;

        if (rejected)
            return MotionOutcome::REJECTED;
    }

    if (handle->is_canceling())
        return MotionOutcome::CANCELED;

    motion_active_.store(true);
    struct ResetMotion { std::atomic<bool>& active; ~ResetMotion(){active.store(false);} } reset_motion{motion_active_};
    if (handle->is_canceling()) return MotionOutcome::CANCELED;
    const auto outcome = move_group_->execute(plan);

    if (handle->is_canceling())
        return MotionOutcome::CANCELED;

    return static_cast<bool>(outcome)
        ? MotionOutcome::SUCCESS
        : MotionOutcome::FAILED;
}

std::optional<
    moveit::planning_interface::MoveGroupInterface::Plan>
InspectProfileServer::planToState(
    const moveit::core::RobotState& start,
    const moveit::core::RobotState& target,
    const std::shared_ptr<GoalHandle>& handle,
    const bool home_return,
    const motion::ProfileInspectionRequest* view_policy)
{
    using Plan =
        moveit::planning_interface::
            MoveGroupInterface::Plan;

    // Conservative inspection-transit limits.
    
     const double max_joint_travel_rad = view_policy ? view_policy->max_step_joint_delta : 1.5;
     const double max_total_travel_rad = view_policy ? view_policy->max_step_joint_total : 4.0;
     double max_step_rad = 0.25;

    const motion::TransitValidator validator =
        [&](const Plan& plan) -> bool
    {
        const auto& jt =
            plan.trajectory_.joint_trajectory;

        if (jt.joint_names.empty() ||
            jt.points.empty())
        {
            return false;
        }

        if (view_policy) {
            moveit::core::RobotState waypoint(start);
            const auto* group=waypoint.getJointModelGroup(planning_group_);
            for (const auto& point : jt.points) {
                if (point.positions.size()!=jt.joint_names.size()) return false;
                for (std::size_t j=0;j<jt.joint_names.size();++j) {
                    if (!std::isfinite(point.positions[j])) return false;
                    waypoint.setVariablePosition(jt.joint_names[j],point.positions[j]);
                }
                waypoint.update();
                std::vector<double> q; waypoint.copyJointGroupPositions(group,q);
                if (!motion::withinJointEnvelope(q,view_policy->home_joints,
                        view_policy->max_home_joint_delta,view_policy->max_home_joint_total) ||
                    !motion::withinProfileViewEnvelope(*view_policy,waypoint.getGlobalLinkTransform(camera_link_))) {
                    RCLCPP_WARN(get_logger(),"NBV transit leaves inspection_home joint/camera envelope");
                    return false;
                }
            }
        }
        double total_travel = 0.0;
        double maximum_joint_travel = 0.0;
        double maximum_step = 0.0;

        for (std::size_t j = 0;
             j < jt.joint_names.size();
             ++j)
        {
            double joint_travel = 0.0;

            for (std::size_t i = 1;
                 i < jt.points.size();
                 ++i)
            {
                const auto& previous =
                    jt.points[i - 1].positions;

                const auto& current =
                    jt.points[i].positions;

                if (previous.size() !=
                        jt.joint_names.size() ||
                    current.size() !=
                        jt.joint_names.size())
                {
                    return false;
                }

                const double step =
                    std::abs(
                        current[j] -
                        previous[j]);

                if (!std::isfinite(step))
                    return false;

                joint_travel += step;

                maximum_step =
                    std::max(
                        maximum_step,
                        step);
            }

            total_travel += joint_travel;

            maximum_joint_travel =
                std::max(
                    maximum_joint_travel,
                    joint_travel);
        }

        const bool accepted =
    home_return ||
    (maximum_joint_travel <= max_joint_travel_rad &&
     total_travel <= max_total_travel_rad &&
     maximum_step <= max_step_rad);

        if (!accepted)
        {
            RCLCPP_WARN(
                get_logger(),
                "Inspection transit rejected: "
                "total=%.3f max_joint=%.3f "
                "max_step=%.3f",
                total_travel,
                maximum_joint_travel,
                maximum_step);
        }

        return accepted;
    };

    // Use the existing portfolio, trajectory scoring,
    // and best-plan selection.
    //
    // false: stop exploring fallbacks once a
    // sufficiently good candidate is found.
    planning_scene::PlanningScenePtr simplification_scene;
    {planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
      if(locked) {simplification_scene=locked->diff();simplification_scene->decoupleParent();}}
    return motion::planTransit(
        *move_group_,
        get_logger(),
        start,
        target,
        validator,
        false,
        [this, &handle](motion::MoveGroup& group, motion::MoveGroup::Plan& plan) {
            moveit_msgs::msg::MotionPlanRequest request;
            group.constructMotionPlanRequest(request);
            const auto result=planning_client_->plan(request, planning_reply_policy_,
                [&]{return handle->is_canceling();});
            if (result.canceled) return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::PREEMPTED);
            if (!result.response) return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT);
            const auto& response=result.response->result;
            if (result.response->status!=action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
                return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED);
            if (response.error_code.val==moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
                plan.start_state_=response.trajectory_start;
                plan.trajectory_=response.planned_trajectory;
                plan.planning_time_=response.planning_time;
            }
            return moveit::core::MoveItErrorCode(response.error_code.val);
        }, simplification_scene);
}



    // if (!move_group_->setJointValueTarget(target))
    //     return std::nullopt;

    // moveit::planning_interface::
    //     MoveGroupInterface::Plan plan;

    // if (!static_cast<bool>(move_group_->plan(plan)))
    //     return std::nullopt;

    // return plan;


bool InspectProfileServer::waitForStability()
{
    const auto timeout =
        std::chrono::milliseconds(
            static_cast<int64_t>(
                stability_timeout_ * 1000.0));

    const bool stable =
        platform_supervision_->waitForStable(
            timeout);

    if (!stable)
    {
        RCLCPP_WARN(
            get_logger(),
            "Platform not stable: %s",
            platform_supervision_->reason().c_str());
    }

    return stable;
}

bool InspectProfileServer::acquireSamples(
    uint32_t count,
    double depth_range,
    const std::function<bool()>& canceled)
{
    if (!rgbd_acquisition_ || count == 0)
        return false;

    uint32_t integrated = 0;
    uint32_t received = 0;
    uint32_t rejected = 0;
    uint32_t timeouts = 0;

    // Boundary is established after stability.
    rclcpp::Time boundary = now();

    while (rclcpp::ok() &&
            integrated < count &&
           !canceled())
    {
        
             
        // retain the collection strategy here, to compensate for irregular kinect behabiour
        auto observation =
            rgbd_acquisition_->acquireAfter(
                boundary, std::chrono::milliseconds(
                    static_cast<int64_t>(
                        acquisition_timeout_ * 1000.0)));

        if (!observation)
        {
            ++timeouts;
            continue;
        }

        ++received;

        boundary = observation->stamp;

        // A viewpoint is accepted only when the
        // platform is stable at acquisition time.
        if (!platform_supervision_->stable())
        {
            ++rejected;
            continue;
        }

        const auto stamp =
            observation->stamp;
        
        const auto& info = *observation->rgb_camera_info;
        const auto& rgb = *observation->rgb;
        const auto& depth = *observation->depth_to_rgb;

        // RCLCPP_INFO(
        //     get_logger(),
        //     "RGBD geometry: "
        //     "rgb=%ux%u depth=%ux%u info=%ux%u "
        //     "fx=%.3f fy=%.3f cx=%.3f cy=%.3f "
        //     "depth_encoding=%s",
        //     rgb.width, rgb.height,
        //     depth.width, depth.height,
        //     info.width, info.height,
        //     info.k[0], info.k[4],
        //     info.k[2], info.k[5],
        //     depth.encoding.c_str());
        
        const auto& t =
            observation->camera_pose.transform.translation;

        // RCLCPP_INFO(
        //     get_logger(),
        //     "Camera TF translation: x=%.3f y=%.3f z=%.3f",
        //     t.x, t.y, t.z);
                

        hb_perception::SceneIntegrationReport registration;
        const bool accepted=scene_model_->addObservation(std::move(*observation),depth_range,&registration);
        publishRegistration(registration,stamp);
        if (accepted)
        {
            if (!first_observation_)
                first_observation_ = stamp;

            ++integrated;
        }
        else
        {
            ++rejected;
        }
    }

    RCLCPP_INFO(
        get_logger(),
        "Acquisition: integrated=%u/%u "
        "received=%u rejected=%u timeouts=%u",
        integrated,
        count,
        received,
        rejected,
        timeouts);

    if (integrated == 0)
        rgbd_acquisition_->logCaptureFailure(
            boundary);

    return integrated >= count;
}

void InspectProfileServer::publishRegistration(
    const hb_perception::SceneIntegrationReport& report, const rclcpp::Time& stamp) {
    const auto sequence=++registration_sequence_;
    const auto& quality=report.registration;
    const auto& p=report.raw_camera_pose.translation();
    const Eigen::Quaterniond q(report.raw_camera_pose.linear());
    const auto& c=report.projected_centroid;
    const auto& shift=quality.centroid_shift;
    RCLCPP_INFO(get_logger(),"[PROFILE PROJECTION] sample=%zu stamp_ns=%lld raw_points=%zu input_points=%zu camera_xyz=[%.5f %.5f %.5f] camera_q_xyzw=[%.6f %.6f %.6f %.6f] projected_centroid=[%.5f %.5f %.5f]",
        sequence,static_cast<long long>(stamp.nanoseconds()),report.raw_points,report.input?report.input->size():0,
        p.x(),p.y(),p.z(),q.x(),q.y(),q.z(),q.w(),c.x(),c.y(),c.z());
    const Eigen::Quaternionf correction(quality.correction.block<3,3>(0,0));
    RCLCPP_INFO(get_logger(),"[PROFILE ICP] sample=%zu seed=%d accepted=%d before_rms_mm=%.3f after_rms_mm=%.3f overlap=%.3f->%.3f matches=%zu centroid_shift_mm=[%.3f %.3f %.3f] rotation_deg=%.3f correction_t=[%.6f %.6f %.6f] correction_q_xyzw=[%.6f %.6f %.6f %.6f] elapsed_ms=%.1f reason='%s'",
        sequence,report.seed,quality.accepted,1000*quality.before_rms_m,1000*quality.after_rms_m,
        quality.before_overlap,quality.after_overlap,quality.correspondences,1000*shift.x(),1000*shift.y(),1000*shift.z(),
        quality.rotation_rad*180/M_PI,quality.correction(0,3),quality.correction(1,3),quality.correction(2,3),
        correction.x(),correction.y(),correction.z(),correction.w(),report.elapsed_ms,quality.reason.c_str());
    if (!report.seed && (shift.norm()>0.02f || quality.rotation_rad>0.052359878 ||
        quality.after_rms_m>0.005 || quality.after_overlap<0.5))
        RCLCPP_WARN(get_logger(),"[PROFILE ICP QUALITY] sample=%zu accepted=%d; large/weak registration retained for multi-section evaluation, no new tight rejection gate",sequence,quality.accepted);
    if (!registration_debug_clouds_) return;
    const auto publish=[&](const hb_perception::PointCloud::ConstPtr& cloud, const auto& publisher) {
        hb_perception::PointCloud limited;
        if (cloud) {
            const std::size_t count=std::min(cloud->size(),std::size_t(registration_debug_max_points_));
            limited.reserve(count);
            for (std::size_t i=0;i<count;++i) limited.push_back((*cloud)[i*cloud->size()/count]);
        }
        sensor_msgs::msg::PointCloud2 message; pcl::toROSMsg(limited,message);
        message.header.frame_id=scene_frame_;message.header.stamp=stamp;
        publisher->publish(message);
    };
    // Empty target on the seed clears the previous action's latched target.
    publish(report.projected,raw_projection_pub_);
    publish(report.input,icp_input_pub_);
    publish(report.registered,registered_cloud_pub_);
    publish(report.target,registration_target_pub_);
}

void InspectProfileServer::publishFitDiagnostics(const ProfileEstimate& estimate) {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action=visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    const auto stamp=now();
    const char* ipn_names[]={"top_flange","top_right_tip","top_right_inner","right_web",
        "bottom_right_inner","bottom_right_tip","bottom_flange","bottom_left_tip",
        "bottom_left_inner","left_web","top_left_inner","top_left_tip"};
    for (const auto& error:estimate.fit_diagnostics.surfaces) {
        const auto index=error.boundary_index;
        const auto* line=std::get_if<hb_perception::LineSegment2D>(&estimate.match.profile.boundary[index]);
        if (!line) continue;
        const std::string name=estimate.match.profile.name.rfind("IPN_",0)==0 && index<12
            ?ipn_names[index]:"boundary_"+std::to_string(index);
        RCLCPP_INFO(get_logger(),"[PROFILE SURFACE] profile=%s surface=%s visible=%d points=%zu signed_mean_mm=%.3f rms_mm=%.3f normal_error_deg=%.2f supported=%d",
            estimate.match.profile.name.c_str(),name.c_str(),error.visible,error.points,
            1000*error.signed_mean_m,1000*error.rms_m,error.normal_error_deg,error.points>0);
        const auto world=[&](const Eigen::Vector2f& xy) {
            const Eigen::Vector3d xyz=estimate.world_from_member*Eigen::Vector3d(xy.x(),xy.y(),0);
            geometry_msgs::msg::Point point;point.x=xyz.x();point.y=xyz.y();point.z=xyz.z();return point;
        };
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id=scene_frame_;marker.header.stamp=stamp;
        marker.ns="surface_fit";marker.id=index;marker.action=marker.ADD;marker.type=marker.LINE_LIST;
        marker.pose.orientation.w=1;marker.scale.x=0.002;
        const float badness=std::clamp(error.rms_m/0.01f,0.0f,1.0f);
        marker.color.r=error.points?badness:0.4f;marker.color.g=error.points?1-badness:0.4f;
        marker.color.b=error.points?0.1f:0.4f;marker.color.a=1;
        marker.points={world(line->a),world(line->b)};markers.markers.push_back(marker);
        marker.ns="surface_fit_text";marker.type=marker.TEXT_VIEW_FACING;marker.points.clear();
        marker.pose.position=world(0.5f*(line->a+line->b));marker.scale.x=0;marker.scale.z=0.008;
        std::ostringstream label;label<<name<<" n="<<error.points;
        if (error.points) label<<std::fixed<<std::setprecision(1)<<" mean="<<1000*error.signed_mean_m<<" rms="<<1000*error.rms_m<<"mm";
        else label<<" unobserved";
        marker.text=label.str();markers.markers.push_back(marker);
    }
    fit_surface_pub_->publish(markers);
}


void InspectProfileServer::publishSceneCloud()
{
    const auto cloud = scene_model_->cloud();

    if (!cloud || cloud->empty())
        return;

    sensor_msgs::msg::PointCloud2 msg;

    pcl::toROSMsg(*cloud, msg);

    msg.header.frame_id = scene_frame_;
    msg.header.stamp = now();

    scene_cloud_pub_->publish(msg);
}

void InspectProfileServer::publishCandidateEvaluations(
    const hb_perception::MultiSectionFit& fit, const std::vector<std::string>& retained,
    uint32_t view_index, double elapsed_ms) {
    hb_robot_interfaces::msg::ProfileCandidateEvaluations message;
    message.header.stamp=now(); message.header.frame_id=scene_frame_;
    message.inspection_id=search_inspection_id_; message.view_index=view_index;
    message.configured_candidates=matching_profiles_.size();
    message.active_candidates=active_profiles_.size(); message.retained_candidates=retained.size();
    message.coarse_points=fit.coarse_points; message.full_points=fit.section.points_2d.size();
    message.two_stage_search=fit_config_.coarse_points_per_section>0;
    message.retained_subset_search=active_profiles_.size()<matching_profiles_.size();
    message.retention_fraction=candidate_retention_fraction_; message.elapsed_ms=elapsed_ms;
    message.score_semantics="support=max(0,1-rms_m/0.02)*inlier_fraction; not a probability; full scores use identical points, refined flags distinguish optimisation";
    const double missing=std::numeric_limits<double>::quiet_NaN();
    for (const auto& profile:matching_profiles_) {
        hb_robot_interfaces::msg::ProfileCandidateEvaluation row;
        row.profile_name=profile.name;
        row.retained_for_next_view=std::find(retained.begin(),retained.end(),profile.name)!=retained.end();
        row.coarse_fit_cost_m=row.coarse_rms_m=row.coarse_inlier_fraction=row.coarse_score=row.coarse_elapsed_ms=missing;
        row.full_fit_cost_m=row.full_rms_m=row.full_inlier_fraction=row.full_score=row.refine_elapsed_ms=missing;
        row.full_pose.orientation.w=1.0;
        const auto it=std::find_if(fit.candidate_evaluations.begin(),fit.candidate_evaluations.end(),[&](const auto& c) {
            return c.full.profile.name==profile.name;
        });
        if (it!=fit.candidate_evaluations.end()) {
            row.evaluated=true; row.refined=it->refined;
            row.coarse_rank=it->coarse_rank; row.full_rank=it->full_rank;
            row.coarse_fit_cost_m=it->coarse.fit_cost; row.coarse_rms_m=it->coarse.rms_dist;
            row.coarse_inlier_fraction=it->coarse.inlier_fraction; row.coarse_score=it->coarse.score;
            row.coarse_elapsed_ms=it->coarse_ms;
            row.full_fit_cost_m=it->full.fit_cost; row.full_rms_m=it->full.rms_dist;
            row.full_inlier_fraction=it->full.inlier_fraction; row.full_score=it->full.score;
            row.refine_elapsed_ms=it->refine_ms;
            const Eigen::Isometry3d pose=matcher_.makeProfilePose(fit.section,it->full).cast<double>();
            row.full_pose=tf2::toMsg(pose);
            row.state=message.two_stage_search?(row.refined?"full_refined":"full_scored_coarse_pose"):"full_search";
            if (!std::isfinite(row.full_fit_cost_m)) row.state="invalid_fit";
            candidate_last_views_[profile.name]=view_index;
            if (row.refined) ++message.refined_candidates;
        } else row.state="retired_not_evaluated";
        row.last_evaluated_view=candidate_last_views_[profile.name];
        message.candidates.push_back(std::move(row));
    }
    candidate_evaluations_pub_->publish(message);
    std::ostringstream names;
    for (const auto& name:retained) {if (names.tellp()>0) names<<",";names<<name;}
    RCLCPP_INFO(get_logger(),"[PROFILE SEARCH RESULT] view=%u active=%u/%u coarse_points=%u full_points=%u refined=%u retained_next=%u names=[%s] elapsed_ms=%.1f; scores=/profile_inspection/candidate_evaluations support_not_probability=1",
        view_index,message.active_candidates,message.configured_candidates,message.coarse_points,message.full_points,
        message.refined_candidates,message.retained_candidates,names.str().c_str(),elapsed_ms);
}

std::optional<InspectProfileServer::ProfileEstimate>
InspectProfileServer::estimateProfile(uint32_t view_index)
{
    const auto cloud = scene_model_->cloud();

    if (!cloud || cloud->empty())
        return std::nullopt;

    std::vector<Eigen::Vector3f> cameras;
    for (const auto& observation:scene_model_->observations()) {
        const auto& t=observation.camera_pose.transform.translation;
        cameras.emplace_back(t.x,t.y,t.z);
    }
    const auto started=std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(),"[PROFILE SEARCH START] view=%u active=%zu configured=%zu coarse_points_per_section=%d refine_top_n=%d",
        view_index,active_profiles_.size(),matching_profiles_.size(),fit_config_.coarse_points_per_section,fit_config_.refine_top_n);
    const auto progress=[&](const char* stage,const hb_perception::ProfileCandidateEvaluation& candidate,
                           std::size_t index,std::size_t total) {
        const bool coarse=std::string(stage)=="coarse";
        const auto& match=coarse?candidate.coarse:candidate.full;
        RCLCPP_INFO(get_logger(),"[PROFILE CANDIDATE] view=%u stage=%s progress=%zu/%zu name=%s cost_mm=%.3f rms_mm=%.3f support=%.3f elapsed_ms=%.1f",
            view_index,stage,index,total,match.profile.name.c_str(),1000*match.fit_cost,1000*match.rms_dist,
            match.score,coarse?candidate.coarse_ms:candidate.refine_ms);
    };
    auto clustered=hb_perception::fitProfileClusters(cloud,integration_config_.fusion_voxel_m,cameras,
        active_profiles_,matcher_,fit_config_,clustering_config_,progress,[&](const std::string& line){
            RCLCPP_INFO(get_logger(),"[PROFILE CLUSTER] view=%u %s",view_index,line.c_str());
        });
    if (!clustered || clustered->fit.matches.empty()) return std::nullopt;
    auto* fit=&clustered->fit;
    std_msgs::msg::String cluster_report;
    cluster_report.data="view="+std::to_string(view_index)+" stamp_ns="+std::to_string(now().nanoseconds())+"\n"+clustered->comparison;
    cluster_comparison_pub_->publish(cluster_report);
    const auto cluster_stamp=now();
    const auto publish_cluster=[&](const hb_perception::PointCloud::ConstPtr& points,const auto& publisher){
        hb_perception::PointCloud sampled;
        const auto count=std::min(points->size(),std::size_t(registration_debug_max_points_));
        for (std::size_t i=0;i<count;++i) sampled.push_back(points->points[i*points->size()/count]);
        sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(sampled,msg);
        msg.header.frame_id=scene_frame_;msg.header.stamp=cluster_stamp;publisher->publish(msg);
    };
    if (registration_debug_clouds_) {
        publish_cluster(clustered->original_cloud,original_cluster_pub_);
        publish_cluster(fit->workpiece.cloud,selected_cluster_pub_);
    }
    auto section=std::make_optional(fit->section);
    const auto& matches=fit->matches;
    const auto& best=matches.front();
    if (!std::isfinite(best.rms_dist)) return std::nullopt;
    RCLCPP_INFO(get_logger(),"[PROFILE AXIS] mode=%s eigenvalues=[%.5f %.5f %.5f] normals=%zu fit_ms=%.1f",
        fit->used_normal_axis?"surface_normals":"PCA_fallback_underconstrained_normals",
        fit->axis.eigenvalues.x(),fit->axis.eigenvalues.y(),fit->axis.eigenvalues.z(),fit->axis.valid_normals,
        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count());
    RCLCPP_INFO(get_logger(),"[PROFILE SECTIONS] usable=%zu/%zu agreement=%d max_shift_mm=%.2f max_rotation_deg=%.2f; agreement is an early-stop target, not an acquisition rejection",
        fit->sections.size(),fit_config_.offsets_m.size(),fit->agreement_target_met,1000*fit->max_translation_m,
        fit->max_rotation_rad*180/M_PI);
    for (const auto& part:fit->sections)
        RCLCPP_INFO(get_logger(),"[PROFILE SECTION] offset_mm=%.1f points=%zu shared_rms_mm=%.3f local_shift_mm=%.3f local_rotation_deg=%.3f",
            1000*part.offset_m,part.points,1000*part.rms_m,1000*part.translation_m,part.rotation_rad*180/M_PI);

    observation_model_.reset();
    observation_model_.setMatch(best);

    if (!observation_model_.integrate(*section))
        return std::nullopt;

    ProfileEstimate estimate;

    estimate.workpiece =
        std::move(fit->workpiece);

    estimate.section =
        std::move(*section);

    estimate.match = best;
    estimate.ranked = matches;
    estimate.identity_separated = hb_perception::profileIdentitySeparated(matches,
        min_model_margin_m_, min_model_relative_margin_);

    estimate.coverage =
        observation_model_.coverageFraction();

    estimate.world_from_member =
        matcher_.makeProfilePose(
            estimate.section,
            estimate.match).cast<double>();

    if (!finiteRigid(
            estimate.world_from_member))
    {
        return std::nullopt;
    }

    estimate.sufficient = estimate.identity_separated && fit->agreement_target_met &&
        best.rms_dist < rms_target_ &&
        best.inlier_fraction >
            inlier_fraction_target_ &&
        estimate.coverage > coverage_target_;
    std::ostringstream policy;
    policy << "best=" << best.profile.name << " rms_mm=" << 1000*best.rms_dist
           << " rms_limit_mm=" << 1000*rms_target_ << " inliers=" << best.inlier_fraction
           << " inliers_min=" << inlier_fraction_target_ << " coverage=" << estimate.coverage
           << " coverage_min=" << coverage_target_ << " identity_separated=" << estimate.identity_separated;
    if (matches.size()>1)
        policy << " runner_up=" << matches[1].profile.name << " runner_up_rms_mm=" << 1000*matches[1].rms_dist
               << " margin_mm=" << 1000*(matches[1].rms_dist-best.rms_dist)
               << " required_margin_mm=" << 1000*std::max(min_model_margin_m_,min_model_relative_margin_*matches[1].rms_dist);
    policy << " candidate_count=" << active_profiles_.size()
           << " configured_candidates=" << matching_profiles_.size()
           << " identity_scope=" << (active_profiles_.size()==matching_profiles_.size()?"configured_library":"retained_subset");
    if (!expected_profile_.empty()) policy << " expected_profile=" << expected_profile_;
    policy << " fit_cost_mm=" << 1000*best.fit_cost << " sections=" << fit->sections.size()
           << " section_agreement=" << fit->agreement_target_met
           << " section_max_shift_mm=" << 1000*fit->max_translation_m
           << " section_max_rotation_deg=" << fit->max_rotation_rad*180/M_PI;
    const auto retained=hb_perception::retainProfileNames(matches,candidate_retention_fraction_,candidate_retention_minimum_);
    publishCandidateEvaluations(*fit,retained,view_index,
        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count());
    policy << " retained_next=" << retained.size();
    policy << " cluster_components=" << clustered->selected_components;
    estimate.selection_reason=policy.str();
    active_profiles_.erase(std::remove_if(active_profiles_.begin(),active_profiles_.end(),[&](const auto& profile) {
        return std::find(retained.begin(),retained.end(),profile.name)==retained.end();
    }),active_profiles_.end());
    estimate.fit_diagnostics=std::move(*fit);
    publishFitDiagnostics(estimate);
    return estimate;
}

void InspectProfileServer::publishProfile(
    const ProfileEstimate& estimate)
{
    const auto& matches = estimate.ranked;

    auto markers =
        matcher_.getVisualization(
            estimate.section,
            matches,
            scene_frame_,
            2);

    const auto stamp = now();

    for (auto& marker : markers.markers)
        marker.header.stamp = stamp;

    profile_marker_pub_->publish(markers);

    auto msg =
        matcher_.getProfileEstimateMsg(
            scene_frame_,
            estimate.section,
            estimate.match);

    msg.header.stamp = stamp;

    // This remains a diagnostic topic.
    profile_estimate_pub_->publish(msg);
}

void InspectProfileServer::publishCoverage(
    const hb_perception::SectionModel& section)
{
    using Marker =
        visualization_msgs::msg::Marker;

    visualization_msgs::msg::MarkerArray array;

    Marker clear;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);

    Marker points;

    points.header.frame_id = scene_frame_;
    points.header.stamp = now();
    points.ns = "profile_support";
    points.id = 0;
    points.type = Marker::POINTS;
    points.action = Marker::ADD;

    points.pose.orientation.w = 1.0;
    points.scale.x = 0.003;
    points.scale.y = 0.003;

    for (const auto& sample :
         observation_model_.coverage())
    {
        const Eigen::Vector2f section_point =
            observation_model_.match().transform *
            sample.position;

        const Eigen::Vector3f world_point =
            section.frame *
            Eigen::Vector3f(
                section_point.x(),
                section_point.y(),
                0.0f);

        geometry_msgs::msg::Point point;

        point.x = world_point.x();
        point.y = world_point.y();
        point.z = world_point.z();

        points.points.push_back(point);

        const float support =
            std::clamp(
                sample.support, 0.0f, 1.0f);

        std_msgs::msg::ColorRGBA color;

        color.r = 1.0f - support;
        color.g = support;
        color.a = 1.0f;

        points.colors.push_back(color);
    }

    array.markers.push_back(
        std::move(points));

    coverage_marker_pub_->publish(array);
}

motion::ProfileInspectionRequest
InspectProfileServer::makeProfileInspectionRequest(
    const InspectProfile::Goal& goal) const
{
    motion::ProfileInspectionRequest request=nbv_policy_;

    request.cam_dist = goal.camera_standoff;
    request.pos_tol = inspection_pos_tol_;
    request.ang_tol = inspection_ang_tol_;
    request.num_candidates = request.sample_home_distance ? 18 : 9;
    request.depth_range = goal.depth_range;
    request.exploration_weight = exploration_weight_;
    request.motion_weight = motion_weight_;

    return request;
}

bool InspectProfileServer::updateWorkpieceCollision(
    const hb_perception::WorkpieceModel& workpiece,
    const std::function<bool()>& canceled, std::string& error)
{
    error="empty inspection cloud";
    if (!workpiece.cloud ||
        workpiece.cloud->empty())
    {
        return false;
    }

    pcl::VoxelGrid<pcl::PointXYZRGB> voxel;

    voxel.setInputCloud(workpiece.cloud);
    voxel.setLeafSize(0.015f, 0.015f, 0.015f);

    Cloud coarse;
    voxel.filter(coarse);

    if (coarse.empty())
        return false;

    CollisionObject object;

    // Normalize once into MoveIt's planning frame. Readback may express the
    // object origin differently; verification compares composed sphere centres.
    Eigen::Isometry3d planning_from_scene;
    {
        planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
        if(!locked || !locked->knowsFrameTransform(scene_frame_)) {
            error="missing planning-frame transform for "+scene_frame_; return false;
        }
        planning_from_scene=locked->getFrameTransform(scene_frame_);
        object.header.frame_id=locked->getPlanningFrame();
    }
    object.header.stamp = now();

    object.id = "inspection_workpiece";
    object.operation = CollisionObject::ADD;
    object.pose.orientation.w = 1.0;

    constexpr double radius = 0.012;

    for (const auto& p : coarse.points)
    {
        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z))
        {
            continue;
        }

        shape_msgs::msg::SolidPrimitive sphere;

        sphere.type =
            shape_msgs::msg::SolidPrimitive::SPHERE;

        sphere.dimensions = {radius};

        geometry_msgs::msg::Pose pose;

        pose.orientation.w = 1.0;
        const Eigen::Vector3d world=planning_from_scene*Eigen::Vector3d(p.x,p.y,p.z);
        pose.position.x = world.x();
        pose.position.y = world.y();
        pose.position.z = world.z();

        object.primitives.push_back(sphere);
        object.primitive_poses.push_back(pose);
    }

    if (object.primitives.empty())
        return false;

    const auto reply=scene_update_->apply(object,scene_update_policy_,canceled);
    error=reply.reason;
    if(!reply.confirmed) return false;
    // Do not depend on a later monitored-scene DDS sample to make the local
    // planner see the geometry that MoveIt has just confirmed.
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff=true; diff.robot_state.is_diff=true;
    diff.world.collision_objects={object};
    RCLCPP_INFO(get_logger(),"[PROFILE SCENE] stage=local_sync_begin");
    if(!planning_scene_monitor_->newPlanningSceneMessage(diff)) {
        error="confirmed remotely but local scene synchronization failed"; return false;
    }
    RCLCPP_INFO(get_logger(),"[PROFILE SCENE] stage=local_sync_complete attempts=%d",reply.attempts);
    return true;
}

std::optional<CollisionObject>
InspectProfileServer::buildCuttingCollision(
    const ProfileEstimate& estimate)
{
    if (!estimate.workpiece.cloud ||
        estimate.workpiece.cloud->empty() ||
        !estimate.section.cloud ||
        estimate.section.cloud->empty() ||
        !finiteRigid(estimate.world_from_member))
    {
        return std::nullopt;
    }

    const Eigen::Isometry3d member_from_world =
        estimate.world_from_member.inverse();

    double z_min =
        std::numeric_limits<double>::infinity();

    double z_max =
        -std::numeric_limits<double>::infinity();

    for (const auto& p :
         estimate.workpiece.cloud->points)
    {
        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z))
        {
            continue;
        }

        const Eigen::Vector3d world(p.x, p.y, p.z);

        const Eigen::Vector3d local =
            member_from_world * world;

        z_min = std::min(z_min, local.z());
        z_max = std::max(z_max, local.z());
    }

    if (!std::isfinite(z_min) ||
        !std::isfinite(z_max) ||
        z_max <= z_min)
    {
        return std::nullopt;
    }

    // The scan bounds need not be physical beam ends. Extend only the collision
    // solid along the member axis, preserving the measured reference and cut plane.
    const double collision_z_min = z_min - workpiece_collision_extension_m_;
    const double collision_z_max = z_max + workpiece_collision_extension_m_;
    if (!std::isfinite(collision_z_min) || !std::isfinite(collision_z_max))
        return std::nullopt;

    auto mesh =
        mesh_builder_.extrude(
            estimate.match.profile,
            collision_z_min,
            collision_z_max);

    if (!mesh ||
        mesh->vertices.empty() ||
        mesh->triangles.empty())
    {
        return std::nullopt;
    }

    CollisionObject object;

    object.header.frame_id = scene_frame_;
    object.header.stamp = now();

    object.id = "wk_workpiece_collision";
    object.operation = CollisionObject::ADD;
    object.pose.orientation.w = 1.0;

    object.meshes.push_back(std::move(*mesh));

    const auto serialized =
        tf2::toMsg(estimate.world_from_member);

    Eigen::Isometry3d roundtrip =
        Eigen::Isometry3d::Identity();

    tf2::fromMsg(serialized, roundtrip);

    if (!matchingPose(
            roundtrip,
            estimate.world_from_member))
    {
        return std::nullopt;
    }

    object.mesh_poses.push_back(serialized);

    RCLCPP_INFO(get_logger(),
        "[WORKPIECE COLLISION EXTENT] profile=%s axis=member_Z observed_m=[%.4f,%.4f] collision_m=[%.4f,%.4f] extension_each_end_m=%.3f; reference_cloud_unchanged=1 cut_endpoints_unchanged=1",
        estimate.match.profile.name.c_str(), z_min, z_max,
        collision_z_min, collision_z_max, workpiece_collision_extension_m_);

    return object;
}

bool InspectProfileServer::commitInitialWorkpiece(
    const ProfileEstimate& estimate,
    const std::shared_ptr<GoalHandle>& handle,
    hb_robot_interfaces::msg::WorkpieceReference&
        committed,
    std::string& error)
{
    if (handle->is_canceling())
    {
        error = "Canceled before commit";
        return false;
    }

    if (!first_observation_)
    {
        error = "No observation timestamp";
        return false;
    }

    if (!platform_supervision_->stable())
    {
        error = "Platform not stable for commit";
        return false;
    }

    auto collision =
        buildCuttingCollision(estimate);

    if (!collision)
    {
        error = "Cannot build final extrusion";
        return false;
    }

    hb_robot_interfaces::msg::WorkpieceReference
        reference;

    reference.estimate =
        matcher_.getProfileEstimateMsg(
            scene_frame_,
            estimate.section,
            estimate.match);

    // Exactly the same pose used by the mesh.
    reference.estimate.pose =
        tf2::toMsg(estimate.world_from_member);

    reference.estimate.header.frame_id =
        scene_frame_;

    reference.estimate.header.stamp = now();

    pcl::toROSMsg(
        *estimate.workpiece.cloud,
        reference.cloud);

    reference.cloud.header =
        reference.estimate.header;

    reference.cloud.header.stamp =
        *first_observation_;

    reference.relocalized = false;
    reference.expected_pose_version = 0;

    // Validate locally before contacting TaskState.
    if (collision->meshes.size() != 1 ||
        collision->mesh_poses.size() != 1 ||
        collision->header.frame_id !=
            reference.estimate.header.frame_id)
    {
        error = "Malformed final collision object";
        return false;
    }

    Eigen::Isometry3d mesh_pose =
        Eigen::Isometry3d::Identity();

    tf2::fromMsg(
        collision->mesh_poses.front(),
        mesh_pose);

    if (!matchingPose(
            mesh_pose,
            estimate.world_from_member))
    {
        error = "Extrusion and reference poses differ";
        return false;
    }

    if (!commit_client_->wait_for_service(3s))
    {
        error = "TaskState commit service unavailable";
        return false;
    }

    auto request =
        std::make_shared<CommitWorkpiece::Request>();

    request->mode =
        CommitWorkpiece::Request::INITIAL;

    request->reference = reference;
    request->collision_object = *collision;

    // INITIAL allocates new authoritative versions.
    request->expected_geometry_version = 0;
    request->expected_pose_version = 0;
    request->expected_scene_version = 0;

    auto future =
        commit_client_->async_send_request(request);

    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(
                commit_timeout_));

    while (rclcpp::ok() &&
           std::chrono::steady_clock::now() <
               deadline)
    {
        if (future.wait_for(50ms) !=
            std::future_status::ready)
        {
            continue;
        }

        const auto response = future.get();

        if (!response->accepted)
        {
            error =
                "TaskState rejected commit: " +
                response->message;

            return false;
        }

        committed = reference;

        RCLCPP_INFO(
            get_logger(),
            "Workpiece committed: "
            "id=%s geometry=%llu pose=%llu scene=%llu",
            response->reference_id.c_str(),
            static_cast<unsigned long long>(
                response->geometry_version),
            static_cast<unsigned long long>(
                response->pose_version),
            static_cast<unsigned long long>(
                response->scene_version));

        return true;
    }

    error =
        "Commit timed out; outcome unknown. "
        "Do not retry until TaskState and MoveIt "
        "have been reconciled";

    return false;
}

void InspectProfileServer::execute(
    const std::shared_ptr<GoalHandle> handle)
{
    std::lock_guard<std::mutex> execution_lock(
        execution_mutex_);

    hb_robot_skills::ScopedRGBDReception reception(
        rgbd_acquisition_, this, tf_buffer_.get(), scene_frame_, rgbd_topic_);
    RCLCPP_INFO(get_logger(), "[PROFILE RGBD] reception=active topic=%s scope=inspection_goal; retained across views/retries", rgbd_topic_.c_str());

    const auto goal = handle->get_goal();

    auto result =
        std::make_shared<InspectProfile::Result>();

    result->success = false;
    result->viewpoints_captured = 0;

    first_observation_.reset();
    scene_model_->clear();
    registration_sequence_=0;
    active_profiles_=matching_profiles_;
    candidate_last_views_.clear();
    std::ostringstream inspection_id;
    for (auto byte:handle->get_goal_id()) inspection_id<<std::hex<<std::setw(2)<<std::setfill('0')<<int(byte);
    search_inspection_id_=inspection_id.str();
    observation_model_.reset();

    auto fail =
        [&](uint8_t code, const std::string& message)
    {
        result->success = false;
        result->result_code = code;
        result->message = message;

        RCLCPP_ERROR(
            get_logger(),
            "Inspection failed: %s",
            message.c_str());

        if (handle->is_canceling())
            handle->canceled(result);
        else
            handle->abort(result);
    };

    auto canceled = [&]() -> bool
    {
        if (!handle->is_canceling())
            return false;

        if (motion_active_.load()) move_group_->stop();

        result->success = false;
        result->result_code =
            InspectProfile::Result::CANCELLED;

        result->message = "Inspection canceled";

        handle->canceled(result);
        return true;
    };

    std::optional<ProfileEstimate> estimate;
    bool latest_fit_usable = false;

    if (get_env_collision_objects_)
    {
        if (canceled()) return;
        if (!waitForStability()) {
            fail(InspectProfile::Result::ACQUISITION_FAILED,
                 "Platform not stable before LiDAR environment capture");
            return;
        }
        if (!environment_client_->wait_for_service(3s)) {
            fail(InspectProfile::Result::ACQUISITION_FAILED,
                 "LiDAR environment service /capture_profile_environment unavailable");
            return;
        }
        RCLCPP_INFO(get_logger(), "[PROFILE ENV] Capturing LiDAR before RGB-D/NBV; robot mask only, no workpiece exclusion");
        auto request = std::make_shared<hb_robot_interfaces::srv::CaptureCutEnvironment::Request>();
        // This endpoint snapshots TaskState revisions itself: no accepted
        // workpiece/scene is required before the first profile observation.
        auto future = environment_client_->async_send_request(request);
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(environment_capture_timeout_);
        // Stay stationary until the service completes, including on cancel.
        // Services cannot be canceled; never start NBV with an update in flight.
        while (rclcpp::ok() && future.wait_for(50ms) != std::future_status::ready) {
            if (std::chrono::steady_clock::now() >= deadline) {
                environment_client_->remove_pending_request(future);
                fail(InspectProfile::Result::ACQUISITION_FAILED,
                     "LiDAR environment capture timed out; remote outcome unknown; no inspection motion started");
                return;
            }
        }
        if (!rclcpp::ok()) return;
        const auto response = future.get();
        if (canceled()) return;
        if (!response || !response->success) {
            fail(InspectProfile::Result::ACQUISITION_FAILED,
                 "LiDAR environment capture failed: " +
                 (response ? response->message : std::string("empty response")));
            return;
        }
        // ApplyPlanningScene has completed remotely. Synchronize the local
        // collision scene before any viewpoint or transit is planned.
        if (!planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene")) {
            fail(InspectProfile::Result::PLANNING_FAILED,
                 "Cannot synchronize captured LiDAR collision objects");
            return;
        }
        RCLCPP_INFO(get_logger(), "[PROFILE ENV] Applied and synchronized: id=%s voxels=%u; %s",
            response->environment_id.c_str(), response->occupied_voxels, response->message.c_str());
    }

    const auto initial =
        move_group_->getCurrentState(2.0);

    if (!initial)
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            "Cannot obtain initial robot state");
        return;
    }

    initial->update();

    moveit::core::RobotState reference_home(*initial);
    if (!reference_home.setToDefaultValues(planning_group_,inspection_home_state_)) {
        fail(InspectProfile::Result::PLANNING_FAILED,"Missing home state for bounded NBV: " + inspection_home_state_); return;
    }
    reference_home.update();
    const Eigen::Isometry3d reference_camera = reference_home.getGlobalLinkTransform(camera_link_);
    std::vector<double> home_joints;
    reference_home.copyJointGroupPositions(planning_group_,home_joints);
    std::vector<Eigen::Isometry3d> captured_camera_poses;
    std::size_t distinct_views=0;
    std::string view_limit_reason="View budget exhausted";

    for (uint32_t view = 0;
         view < goal->max_views;
         ++view)
    {
        if (canceled())
            return;

        if (!waitForStability())
        {
            if (canceled())
                return;

            fail(
                InspectProfile::Result::
                    ACQUISITION_FAILED,
                "Platform not stable before acquisition");
            return;
        }

        const bool acquired =
            acquireSamples(
                goal->samples_per_view,
                goal->depth_range,
                [&]()
                {
                    return handle->is_canceling();
                });

        if (canceled())
            return;

        if (!acquired)
        {
            fail(
                InspectProfile::Result::
                    ACQUISITION_FAILED,
                "RGB-D acquisition failed");
            return;
        }

        ++result->viewpoints_captured;
        const auto captured_state=move_group_->getCurrentState(2.0);
        if (!captured_state) {
            fail(InspectProfile::Result::ACQUISITION_FAILED,"Cannot establish acquired viewpoint pose"); return;
        }
        captured_state->update();
        captured_camera_poses.push_back(captured_state->getGlobalLinkTransform(camera_link_));

        scene_model_->downsample(integration_config_.fusion_voxel_m);
        publishSceneCloud();

        auto updated_estimate = estimateProfile(view+1);
        latest_fit_usable = updated_estimate.has_value();
        if (updated_estimate) estimate = std::move(updated_estimate);
        else if (estimate)
            RCLCPP_WARN(get_logger(),"[PROFILE FIT] No usable updated fit; retaining the last usable estimate");

        if (estimate)
        {
            const auto publish_started=std::chrono::steady_clock::now();
            RCLCPP_INFO(get_logger(),"[PROFILE POSTFIT] view=%u stage=diagnostics_begin",view+1);
            publishProfile(*estimate);
            publishCoverage(estimate->section);
            RCLCPP_INFO(get_logger(),"[PROFILE POSTFIT] view=%u stage=metrics_begin",view+1);

            std_msgs::msg::Float64 rms;
            rms.data =
                estimate->match.rms_dist * 1000.0;

            rms_pub_->publish(rms);

            std_msgs::msg::Float64 inliers;
            inliers.data =
                estimate->match.inlier_fraction;

            inlier_pub_->publish(inliers);

            std_msgs::msg::Float64 coverage;
            coverage.data = estimate->coverage;

            coverage_pub_->publish(coverage);
            RCLCPP_INFO(get_logger(),"[PROFILE POSTFIT] view=%u stage=diagnostics_complete elapsed_ms=%.1f",
                view+1,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-publish_started).count());

            RCLCPP_INFO(
                get_logger(),
                "View %u: %s RMS=%.2f mm "
                "inliers=%.3f coverage=%.3f",
                view + 1,
                estimate->match.profile.name.c_str(),
                rms.data,
                inliers.data,
                coverage.data);

            auto history=makeProfileInspectionRequest(*goal);
            history.target_world=estimate->world_from_member.translation();
            for (const auto& pose:captured_camera_poses)
                if (motion::nearestViewSeparation(history,pose)>=history.min_view_separation_rad)
                    history.visited_camera_poses.push_back(pose);
            distinct_views=history.visited_camera_poses.size();
            std_msgs::msg::String status;
            status.data=estimate->selection_reason+" updated_fit="+std::to_string(latest_fit_usable)+" distinct_views="+std::to_string(distinct_views)+
                " early_stop_target_views="+std::to_string(min_distinct_views_);
            selection_pub_->publish(status);
            RCLCPP_INFO(get_logger(),"[PROFILE SELECTION] %s",status.data.c_str());
            std::string scene_error;
            if (!updateWorkpieceCollision(estimate->workpiece,
                    [&] { return handle->is_canceling(); },scene_error)) {
                if(canceled() || !rclcpp::ok()) return;
                // Return the measurements even after the bounded retry budget
                // is exhausted. Do not advertise an unconfirmed scene as an
                // accepted workpiece or start a home/next-view motion.
                result->profile_name=estimate->match.profile.name;
                result->rms_error=estimate->match.rms_dist;
                result->coverage=estimate->coverage;
                result->inlier_fraction=estimate->match.inlier_fraction;
                result->profile_pose.header.frame_id=scene_frame_;
                result->profile_pose.header.stamp=now();
                result->profile_pose.pose=tf2::toMsg(estimate->world_from_member);
                status.data="mode=best_available_uncommitted stop_reason='scene retry budget exhausted: "+
                    scene_error+"' "+estimate->selection_reason;
                selection_pub_->publish(status);
                RCLCPP_ERROR(get_logger(),"[PROFILE BEST AVAILABLE] %s; captured_views=%u retained=1 stationary=1",
                    status.data.c_str(),result->viewpoints_captured);
                fail(InspectProfile::Result::PLANNING_FAILED,
                    "Scene synchronization retries exhausted; best estimate retained in result and diagnostics; "
                    "stationary, workpiece not committed: "+scene_error);
                return;
            }
            if (latest_fit_usable && estimate->sufficient && distinct_views>=static_cast<std::size_t>(min_distinct_views_)) {
                view_limit_reason="Fit and view-diversity targets reached";
                break;
            }
        }

        if (view + 1 >= goal->max_views)
            break;

        if (!estimate)
        {
            fail(
                InspectProfile::Result::
                    INSUFFICIENT_GEOMETRY,
                "No provisional profile for NBV");
            return;
        }

        auto request =
            makeProfileInspectionRequest(*goal);

        request.world_from_member =
            estimate->world_from_member;

        request.target_world =
            estimate->world_from_member.translation();

        const auto start =
            move_group_->getCurrentState(2.0);

        if (!start)
        {
            fail(
                InspectProfile::Result::
                    PLANNING_FAILED,
                "Cannot obtain robot state for NBV");
            return;
        }

        start->update();

        request.current_camera_pose =
            start->getGlobalLinkTransform(
                camera_link_);

        request.reference_camera_pose = reference_camera;
        request.home_joints=home_joints;
        request.visited_camera_poses=captured_camera_poses;

        const auto candidates =
            nbv_planner_->debugCandidates(
                request, estimate->match);

        for (std::size_t i = 0;
             i < candidates.size(); ++i)
        {
            const double gain =
                nbv_planner_->predictedCoverageGain(
                    request,
                    candidates[i].nominal_cam_pose,
                    observation_model_);

            publishCameraPose(
                candidates[i].nominal_cam_pose,
                "nbv_candidates",
                static_cast<int>(100 + 4 * i),
                gain);
        }

        std::optional<motion::ProfileViewSolution>
            next_view;

        {
            planning_scene_monitor::
                LockedPlanningSceneRO locked(
                    planning_scene_monitor_);

            if (!locked)
            {
                fail(
                    InspectProfile::Result::
                        PLANNING_FAILED,
                    "Planning scene unavailable");
                return;
            }

            auto snapshot = locked->diff();

            next_view =
                nbv_planner_->plan(
                    *start,
                    request,
                    observation_model_,
                    snapshot);
        }

        if (!next_view)
        {
            view_limit_reason="No distinct reachable viewpoint inside " + inspection_home_state_ + " joint/camera bounds";
            RCLCPP_WARN(get_logger(),"%s; returning home before selection result",view_limit_reason.c_str());
            break;
        }

        publishCameraPose(
            next_view->candidate.actual_cam_pose,
            "nbv_ik_solution",
            10,
            next_view->candidate.predicted_gain);

        auto plan =
            planToState(
                *start,
                next_view->robot_state, handle, false, &request);

        if (canceled()) return;

        if (!plan)
        {
            view_limit_reason="No validated bounded transit to next viewpoint";
            RCLCPP_WARN(get_logger(),"%s; returning home before selection result",view_limit_reason.c_str());
            break;
        }

        const auto outcome =
            executeApprovedPlan(
                *start,
                *plan,
                handle,
                "inspect next viewpoint");

        if (outcome == MotionOutcome::CANCELED)
        {
            canceled();
            return;
        }

        if (outcome != MotionOutcome::SUCCESS)
        {
            fail(
                InspectProfile::Result::
                    PLANNING_FAILED,
                "Viewpoint motion not completed");
            return;
        }
    }

    if (canceled())
        return;

    if (!estimate)
    {
        fail(
            InspectProfile::Result::
                INSUFFICIENT_GEOMETRY,
            "No final profile estimate");
        return;
    }

    // Quality targets terminate exploration early; they are not admission
    // thresholds. Commit the best available usable fit after approved home return.
    const auto home_start =
        move_group_->getCurrentState(2.0);

    if (!home_start)
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            "Cannot obtain state for inspection home");
        return;
    }

    home_start->update();

    moveit::core::RobotState home(
        move_group_->getRobotModel());

    if (!home.setToDefaultValues(
            planning_group_,
            inspection_home_state_))
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            "Missing home state: " + inspection_home_state_);
        return;
    }

    const auto home_plan =
        planToState(*home_start, home, handle, true);

    if (canceled()) return;

    if (!home_plan)
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            "Cannot plan inspection home");
        return;
    }

    const auto home_outcome =
        executeApprovedPlan(
            *home_start,
            *home_plan,
            handle,
            "return inspection home");

    if (home_outcome == MotionOutcome::CANCELED)
    {
        canceled();
        return;
    }

    if (home_outcome != MotionOutcome::SUCCESS)
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            "Inspection home not completed");
        return;
    }

    if (canceled())
        return;

    if (!waitForStability())
    {
        fail(
            InspectProfile::Result::MOTION_FAILED,
            "Platform not stable for final commit");
        return;
    }

    const bool targets_met=latest_fit_usable && estimate->sufficient &&
        distinct_views>=static_cast<std::size_t>(min_distinct_views_);
    const std::string selection_summary=std::string("mode=")+(targets_met?"target_reached":"best_available")+
        " stop_reason='"+view_limit_reason+"' "+estimate->selection_reason+
        " distinct_views="+std::to_string(distinct_views)+" target_views="+std::to_string(min_distinct_views_);
    std_msgs::msg::String selection_status;
    selection_status.data=selection_summary;
    selection_pub_->publish(selection_status);
    if (targets_met) RCLCPP_INFO(get_logger(),"[PROFILE COMPLETE] %s",selection_summary.c_str());
    else RCLCPP_WARN(get_logger(),"[PROFILE BEST AVAILABLE] %s",selection_summary.c_str());

    hb_robot_interfaces::msg::WorkpieceReference
        committed;

    std::string error;

    if (!commitInitialWorkpiece(
            *estimate,
            handle,
            committed,
            error))
    {
        fail(
            InspectProfile::Result::PLANNING_FAILED,
            error);
        return;
    }

    result->profile_name =
        estimate->match.profile.name;

    result->rms_error =
        estimate->match.rms_dist;

    result->coverage =
        estimate->coverage;

    result->inlier_fraction =
        estimate->match.inlier_fraction;

    result->profile_pose.header =
        committed.estimate.header;

    result->profile_pose.pose =
        committed.estimate.pose;

    result->success = true;
    result->result_code =
        InspectProfile::Result::SUCCESS;

    result->message =
        "Profile inspection completed; workpiece committed by TaskState; "+selection_summary;

    handle->succeed(result);
}

void InspectProfileServer::publishCameraPose(
    const Eigen::Isometry3d& pose,
    const std::string& ns,
    int id,
    std::optional<double> gain)
{
    visualization_msgs::msg::MarkerArray array;

    constexpr double length = 0.15;
    constexpr double shaft = 0.006;
    constexpr double head = 0.014;
    constexpr double head_length = 0.02;

    const std::array<std::array<float, 3>, 3>
        colors{{
            {{1.0f, 0.0f, 0.0f}},
            {{0.0f, 1.0f, 0.0f}},
            {{0.0f, 0.0f, 1.0f}}
        }};

    for (int axis = 0; axis < 3; ++axis)
    {
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id =
            move_group_->getRobotModel()
                ->getModelFrame();

        marker.header.stamp = now();

        marker.ns = ns;
        marker.id = id + axis;

        marker.type =
            visualization_msgs::msg::Marker::ARROW;

        marker.action =
            visualization_msgs::msg::Marker::ADD;

        marker.pose.orientation.w = 1.0;

        const Eigen::Vector3d origin =
            pose.translation();

        const Eigen::Vector3d end =
            origin +
            length * pose.linear().col(axis);

        geometry_msgs::msg::Point p0, p1;

        p0.x = origin.x();
        p0.y = origin.y();
        p0.z = origin.z();

        p1.x = end.x();
        p1.y = end.y();
        p1.z = end.z();

        marker.points = {p0, p1};

        marker.scale.x = shaft;
        marker.scale.y = head;
        marker.scale.z = head_length;

        marker.color.r = colors[axis][0];
        marker.color.g = colors[axis][1];
        marker.color.b = colors[axis][2];
        marker.color.a = 1.0f;

        array.markers.push_back(
            std::move(marker));
    }

    if (gain)
    {
        visualization_msgs::msg::Marker label;

        label.header.frame_id =
            move_group_->getRobotModel()
                ->getModelFrame();

        label.header.stamp = now();

        label.ns = ns;
        label.id = id + 3;

        label.type =
            visualization_msgs::msg::Marker::
                TEXT_VIEW_FACING;

        label.action =
            visualization_msgs::msg::Marker::ADD;

        label.pose.orientation.w = 1.0;

        label.pose.position.x =
            pose.translation().x();

        label.pose.position.y =
            pose.translation().y();

        label.pose.position.z =
            pose.translation().z() + 0.1;

        label.scale.z = 0.045;

        label.color.r = 1.0f;
        label.color.g = 1.0f;
        label.color.b = 1.0f;
        label.color.a = 1.0f;

        std::ostringstream text;

        text << std::fixed
             << std::setprecision(3)
             << "Gain: " << *gain;

        label.text = text.str();

        array.markers.push_back(
            std::move(label));
    }

    camera_pose_pub_->publish(array);
}

}  // namespace hb_robot_skills

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<
            hb_robot_skills::InspectProfileServer>();

    try
    {
        node->initialize();
    }
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(
            node->get_logger(),
            "Inspection initialization failed: %s",
            e.what());

        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::MultiThreadedExecutor executor;

    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
