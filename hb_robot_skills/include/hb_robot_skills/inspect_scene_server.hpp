#pragma once
#include <memory>
#include <thread>
#include <mutex>
#include <thread>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <Eigen/Geometry>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "hb_robot_perception/cropped_rgbd_acquisition.hpp"
#include "hb_robot_perception/scene_model.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/exploration_types.hpp"
#include <hb_robot_interfaces/action/inspect_scene.hpp>
#include "hb_robot_interfaces/srv/approve_motion.hpp"
#include <condition_variable>

namespace hb_robot_skills{

    class InspectSceneServer : public rclcpp::Node
     {
    public:
        using InspectScene = hb_robot_interfaces::action::InspectScene;
        using GoalHandleInspectScene = rclcpp_action::ServerGoalHandle<InspectScene>;

        explicit InspectSceneServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    
        void initialize();
    
    private :

        ///APPROVAL STUFF
        rclcpp::Service<hb_robot_interfaces::srv::ApproveMotion>::SharedPtr approval_service_;
        std::mutex approval_mutex_;
        std::condition_variable approval_cv_;
        bool motion_approved_{false};

        void handleApproval(const std::shared_ptr<hb_robot_interfaces::srv::ApproveMotion::Request> request,
        std::shared_ptr<hb_robot_interfaces::srv::ApproveMotion::Response>response);

        rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID & uuid, 
            std::shared_ptr<const InspectScene::Goal> goal);

        rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleInspectScene> goal_handle);

        void handleAccepted(const std::shared_ptr<GoalHandleInspectScene> goal_handle);
        void execute(const std::shared_ptr<GoalHandleInspectScene> goal_handle);
        
        void publishViewpointMarker(const std::vector<geometry_msgs::msg::Pose> &viewpoints);
        motion::ExplorationRequest makeExplorationRequest(
            const InspectScene::Goal& goal) const;
        
        
        void publishSceneCloud();

        std::optional<moveit::planning_interface::MoveGroupInterface::Plan> planToView(
            const moveit::core::RobotState& start_state,
            const motion::ViewSolution &view 
        );

        std::optional<moveit::planning_interface::MoveGroupInterface::Plan> planToState(
            const moveit::core::RobotState& start_state,
            const moveit::core::RobotState& target_state
        );
        
        bool moveToView(const moveit::core::RobotState& target_state);
        bool waitForStability();
        bool acquireSamples(uint32_t sample_count, double depth_range);
        bool registerView();
        bool moveHome();

        void publishFeedback(const std::shared_ptr<GoalHandleInspectScene>& goal_handle,
            uint32_t current_viewpoint, uint32_t total_viewpoints, uint8_t phase);
        

        void abortGoal(const std::shared_ptr<GoalHandleInspectScene>& goal_handle,
            uint8_t result_code,
            uint32_t viewpoints_captured,
            const std::string& message);
        
        void cancelGoal(const std::shared_ptr<GoalHandleInspectScene>& goal_handle,
                        uint32_t viewpoints_captured
        );
        
        rclcpp_action::Server<InspectScene>::SharedPtr action_server_;

        rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_traj_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viewpoint_marker_pub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scene_cloud_pub_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
        std::unique_ptr<motion::ExplorationPlanner> exploration_planner_;
        
        std::string planning_group_;
        std::string inspection_home_state_;
        std::string camera_link_;
        double planning_time_;
        double stability_timeout_;
        std::mutex execution_mutex_;
        bool skip_motion_{true};
        bool require_plan_approval_{false};
        
        std::shared_ptr<hb_perception::SceneModel> scene_model_;
        std::unique_ptr<hb_perception::CroppedRGBDAcquisition> rgbd_acquisition_;
        // configure acquisition stuff
        std::string rgb_topic_;
        std::string depth_topic_;
        std::string camera_info_topic_;
        std::string scene_frame_;
        double acquisition_timeout_;


        

        // tf buffer stuff
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    
};


}

