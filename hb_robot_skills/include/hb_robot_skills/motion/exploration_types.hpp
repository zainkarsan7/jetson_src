#pragma once
#include <Eigen/Geometry>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/constraints.hpp>
#include <vector>
#include <cstddef>
namespace hb_robot_skills::motion{




    struct ExplorationRequest{
        Eigen::Isometry3d center_pose = Eigen::Isometry3d::Identity();
        // pass the center pose and ask for samples in this
        // range x and y, then give some sphere of candidates
        // with pos tolerance and orientation tolerance
        double range_x{0.0};
        double range_y{0.0};

        double pos_tol{0.05};
        double roll_tol{0.1};
        bool optical_station_sampling{false}; // Deterministic position/optical-roll search, opt-in.

        std::size_t num_viewpoints{1};

        std::size_t num_candidates{3};
        double ik_timeout{0.02};
        double joint_delta{1.2};
        // Sampling uses the view frame. Existing callers use the model link
        // itself (+X forward); RGB-D inspection supplies an optical frame (+Z).
        Eigen::Vector3d roll_axis = Eigen::Vector3d::UnitX();
        Eigen::Isometry3d link_from_view = Eigen::Isometry3d::Identity();
        

    };

    struct ProfileInspectionRequest{

        Eigen::Isometry3d world_from_member = Eigen::Isometry3d::Identity();
        Eigen::Vector3d target_world = Eigen::Vector3d::Zero();
        Eigen::Isometry3d current_camera_pose= Eigen::Isometry3d::Identity();
        Eigen::Isometry3d reference_camera_pose= Eigen::Isometry3d::Identity();

        // All NBV bounds are relative to the named inspection_home, never
        // recentered on the latest viewpoint. +X is the camera body forward.
        std::vector<double> home_joints;
        std::vector<Eigen::Isometry3d> visited_camera_poses;
        double max_orbit_rad = 0.5235987756; // +/-30 degrees, front side only
        double min_view_separation_rad = 0.2617993878; // 15 degrees
        double max_home_distance_m = 0.35;
        double max_home_joint_delta = 1.2;
        double max_home_joint_total = 3.0;
        double max_step_joint_delta = 1.0;
        double max_step_joint_total = 3.0;
        double diversity_weight = 8.0;
        double horizontal_fov_rad = 1.3962634016; // Configurable camera-body frustum.
        double vertical_fov_rad = 1.0471975512;
        double depth_range = 0.75;
        double novelty_angle_rad = 0.5235987756;
        double roll_tol = 0.35;
        double cam_dist = 0.5;
        

        double min_information_gain = 0.01;
        double max_motion_cost = 3.0;

        double exploration_weight = 100.0;
        double motion_weight = 0.5;

        double pos_tol{0.1};
        double ang_tol{0.3};

        std::size_t num_samples{25};

        std::size_t num_candidates{12};
        double ik_timeout{0.05};
        double joint_delta{1.2};

    };

    struct ProfileViewCandidate{

        Eigen::Isometry3d nominal_cam_pose = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d actual_cam_pose = Eigen::Isometry3d::Identity();
        
        
        double predicted_gain = 0.0;
        double visibility_score = 0.0;
        double motion_cost = 0.0;
        double total_score = 0.0;

        moveit_msgs::msg::Constraints view_constraints;


    };

    struct ProfileViewSolution{
        moveit::core::RobotState robot_state;
        ProfileViewCandidate candidate;
        explicit ProfileViewSolution(const moveit::core::RobotState& state):
        robot_state(state){}
    };



    struct ViewCandidate{
        Eigen::Isometry3d nominal_pose = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d candidate_pose = Eigen::Isometry3d::Identity();
        // organize the candidates about a nominal pose, 
        // get candidates about this pose.
        double pos_error{0.0};
        double roll_offset{0.0};
    };


    struct ViewSolution{

        Eigen::Isometry3d nominal_pose = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d cam_pose = Eigen::Isometry3d::Identity();
        moveit::core::RobotState robot_state;
        double motion_cost{0.0};
        //save the robot state, the ik solution, and 
        // the cost of motion calculated from scoreSoln

        ViewSolution(const moveit::core::RobotState& state):
        robot_state(state){};

    };

    struct ExplorationPlan{
        std::vector<ViewSolution> views;
        std::size_t n_requested_views;
        std::size_t n_succeeded_views;
        // after a request return this plan with view solutions
        bool complete{false};
    };


}
