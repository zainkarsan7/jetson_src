
#pragma once

#include <memory>
#include <thread>
#include <mutex>
#include <atomic>
#include <string>
#include <vector>
#include <optional>
#include <functional>
#include <condition_variable>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <Eigen/Geometry>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include "hb_robot_skills/profile_scene_update.hpp"
#include "hb_robot_skills/profile_planning_client.hpp"
#include "hb_robot_skills/profile_approval.hpp"

#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include "hb_robot_perception/profile_multisection.hpp"
#include "hb_robot_perception/profile_clustering.hpp"

#include <hb_robot_interfaces/action/inspect_profile.hpp>
#include <hb_robot_interfaces/srv/approve_motion.hpp>
#include <hb_robot_interfaces/srv/commit_workpiece.hpp>
#include <hb_robot_interfaces/srv/capture_cut_environment.hpp>
#include <hb_robot_interfaces/msg/profile_estimate.hpp>
#include <hb_robot_interfaces/msg/profile_candidate_evaluations.hpp>
#include <hb_robot_interfaces/msg/workpiece_reference.hpp>
#include "hb_robot_perception/rgbd_acquisition.hpp"
#include "hb_robot_perception/cropped_rgbd_acquisition.hpp"
#include "hb_robot_perception/scene_model.hpp"
#include "hb_robot_perception/workpiece_extractor.hpp"
#include "hb_robot_perception/profile_matcher.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include "hb_robot_perception/profile_observation_model.hpp"
#include "hb_robot_perception/profile_mesh_builder.hpp"

#include "hb_robot_skills/platform_supervision_client.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/exploration_types.hpp"

namespace hb_robot_skills {

class InspectProfileServer : public rclcpp::Node {
public:
    using InspectProfile =
        hb_robot_interfaces::action::InspectProfile;

    using GoalHandle =
        rclcpp_action::ServerGoalHandle<InspectProfile>;

    using CommitWorkpiece =
        hb_robot_interfaces::srv::CommitWorkpiece;

    explicit InspectProfileServer(
        const rclcpp::NodeOptions& options =
            rclcpp::NodeOptions());

    ~InspectProfileServer() override;

    void initialize();

private:
    enum class MotionOutcome {
        SUCCESS,
        REJECTED,
        CANCELED,
        FAILED
    };

    struct ProfileEstimate {
        hb_perception::WorkpieceModel workpiece;
        hb_perception::SectionModel section;
        hb_perception::ProfileMatch match;

        Eigen::Isometry3d world_from_member =
            Eigen::Isometry3d::Identity();

        float coverage = 0.0f;
        bool sufficient = false;
        bool identity_separated = false;
        std::vector<hb_perception::ProfileMatch> ranked;
        std::string selection_reason;
        hb_perception::MultiSectionFit fit_diagnostics;
    };

    rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID&,
        std::shared_ptr<const InspectProfile::Goal>);

    rclcpp_action::CancelResponse handleCancel(
        const std::shared_ptr<GoalHandle>);

    void handleAccepted(
        const std::shared_ptr<GoalHandle>);

    void execute(
        const std::shared_ptr<GoalHandle>);

    MotionOutcome executeApprovedPlan(
        const moveit::core::RobotState& start,
        const moveit::planning_interface::
            MoveGroupInterface::Plan& plan,
        const std::shared_ptr<GoalHandle>& handle,
        const std::string& description);

    void handleApproval(
        const std::shared_ptr<
            hb_robot_interfaces::srv::ApproveMotion::Request>,
        std::shared_ptr<
            hb_robot_interfaces::srv::ApproveMotion::Response>);

    std::optional<
        moveit::planning_interface::MoveGroupInterface::Plan>
    planToState(
        const moveit::core::RobotState& start,
        const moveit::core::RobotState& target,
        const std::shared_ptr<GoalHandle>& handle,
        const bool return_home = false,
        const motion::ProfileInspectionRequest* view_policy = nullptr
    );

    motion::ProfileInspectionRequest
    makeProfileInspectionRequest(
        const InspectProfile::Goal&) const;

    bool waitForStability();

    bool acquireSamples(
        uint32_t count,
        double depth_range,
        const std::function<bool()>& canceled);

    std::optional<ProfileEstimate> estimateProfile(uint32_t view_index);
    void publishCandidateEvaluations(const hb_perception::MultiSectionFit&,
        const std::vector<std::string>& retained, uint32_t view_index, double elapsed_ms);

    void publishProfile(
        const ProfileEstimate&);

    void publishCoverage(
        const hb_perception::SectionModel&);

    void publishSceneCloud();
    void publishRegistration(const hb_perception::SceneIntegrationReport&, const rclcpp::Time&);
    void publishFitDiagnostics(const ProfileEstimate&);

    void publishCameraPose(
        const Eigen::Isometry3d&,
        const std::string& ns,
        int id,
        std::optional<double> gain = std::nullopt);

    bool updateWorkpieceCollision(
        const hb_perception::WorkpieceModel&,
        const std::function<bool()>& canceled, std::string& error);

    std::optional<moveit_msgs::msg::CollisionObject>
    buildCuttingCollision(
        const ProfileEstimate&);

    bool commitInitialWorkpiece(
        const ProfileEstimate&,
        const std::shared_ptr<GoalHandle>&,
        hb_robot_interfaces::msg::WorkpieceReference&,
        std::string& error);

    hb_perception::WorkpieceExtractor extractor_;
    hb_perception::ProfileMatcher matcher_;
    hb_perception::ProfileObservationModel
        observation_model_;
    hb_perception::ProfileMeshBuilder mesh_builder_;

    std::shared_ptr<hb_perception::SceneModel>
        scene_model_;

    std::unique_ptr<hb_perception::CroppedRGBDAcquisition>
        rgbd_acquisition_;

    std::unique_ptr<PlatformSupervisionClient>
        platform_supervision_;

    std::unique_ptr<motion::NBVPlanner>
        nbv_planner_;

    std::unique_ptr<
        moveit::planning_interface::MoveGroupInterface>
        move_group_;

    planning_scene_monitor::PlanningSceneMonitorPtr
        planning_scene_monitor_;

    std::unique_ptr<ProfileSceneUpdate> scene_update_;
    ProfileSceneUpdate::Policy scene_update_policy_;
    std::unique_ptr<ProfilePlanningClient> planning_client_;
    ProfilePlanningClient::Policy planning_reply_policy_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener>
        tf_listener_;

    rclcpp_action::Server<InspectProfile>::SharedPtr
        action_server_;

    rclcpp::Service<
        hb_robot_interfaces::srv::ApproveMotion>::SharedPtr
        approval_service_;

    rclcpp::Client<CommitWorkpiece>::SharedPtr
        commit_client_;
    rclcpp::Client<hb_robot_interfaces::srv::CaptureCutEnvironment>::SharedPtr
        environment_client_;

    rclcpp::Publisher<
        moveit_msgs::msg::DisplayTrajectory>::SharedPtr
        display_traj_pub_;

    rclcpp::Publisher<
        sensor_msgs::msg::PointCloud2>::SharedPtr
        scene_cloud_pub_;

    rclcpp::Publisher<
        visualization_msgs::msg::MarkerArray>::SharedPtr
        profile_marker_pub_,
        coverage_marker_pub_,
        camera_pose_pub_;

    rclcpp::Publisher<
        hb_robot_interfaces::msg::ProfileEstimate>::SharedPtr
        profile_estimate_pub_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr
        rms_pub_,
        inlier_pub_,
        coverage_pub_;


    std::string planning_group_;
    std::string inspection_home_state_;
    std::string camera_link_;
    std::string rgb_topic_;
    std::string depth_topic_;
     std::string rgbd_topic_;
    std::string camera_info_topic_;
    std::string scene_frame_;

    double planning_time_ = 5.0;
    double stability_timeout_ = 5.0;
    double acquisition_timeout_ = 5.0;
    double commit_timeout_ = 10.0;
    double workpiece_collision_extension_m_ = 0.02;
    bool get_env_collision_objects_ = false;
    double environment_capture_timeout_ = 120.0;

    float rms_target_ = 0.004f;
    float inlier_fraction_target_ = 0.6f;
    float coverage_target_ = 0.4f;

    motion::ProfileInspectionRequest nbv_policy_;
    int min_distinct_views_ = 3;
    double min_model_margin_m_ = 0.00075;
    double min_model_relative_margin_ = 0.15;
    std::string expected_profile_;
    std::vector<hb_perception::ProfileModel> matching_profiles_;
    std::vector<hb_perception::ProfileModel> active_profiles_;
    double candidate_retention_fraction_=1.0;
    int candidate_retention_minimum_=2;
    std::string search_inspection_id_;
    std::unordered_map<std::string,uint32_t> candidate_last_views_;
    rclcpp::Publisher<hb_robot_interfaces::msg::ProfileCandidateEvaluations>::SharedPtr
        candidate_evaluations_pub_;
    hb_perception::MultiSectionConfig fit_config_;
    hb_perception::ProfileClusteringConfig clustering_config_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr original_cluster_pub_, selected_cluster_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cluster_comparison_pub_;
    hb_perception::SceneIntegrationConfig integration_config_;
    bool registration_debug_clouds_=true;
    int registration_debug_max_points_=12000;
    std::size_t registration_sequence_=0;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        raw_projection_pub_, icp_input_pub_, registered_cloud_pub_, registration_target_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr fit_surface_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr selection_pub_;
    double exploration_weight_ = 100.0;

    double motion_weight_ = 0.5;
    double inspection_pos_tol_ = 0.03;
    double inspection_ang_tol_ = 0.1;
        
    bool skip_motion_ = true;
    bool require_plan_approval_ = true;

    std::mutex approval_mutex_;
    std::condition_variable approval_cv_;
    ProfileApproval approval_;
    std::atomic<bool> motion_active_{false};

    std::mutex execution_mutex_;
    std::atomic<bool> busy_{false};
    std::thread worker_;

    std::optional<rclcpp::Time> first_observation_;
};

}  // namespace hb_robot_skills
