#pragma once
#include "hb_robot_interfaces/msg/profile_estimate.hpp"
#include "hb_robot_perception/profile_types.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/position_constraint.hpp>
#include <moveit_msgs/msg/orientation_constraint.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/constraint_samplers/constraint_sampler_manager.h>
#include <moveit/constraint_samplers/default_constraint_samplers.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Geometry>
#include <optional>
#include <string>
#include <vector>
#include <functional>
#include <array>

namespace hb_robot_skills::motion{









struct CutPathPoint{

    Eigen::Vector3f pos = Eigen::Vector3f::Zero();
    Eigen::Vector3f tangent = Eigen::Vector3f::UnitX();
    Eigen::Vector3f srf_norm = Eigen::Vector3f::UnitZ();

};

struct RobotWorkpieceContact
{

    std::string robot_link;
    Eigen::Vector3d pos_world;
    Eigen::Vector3d normal_world;
    double depth;
};

static std::vector<RobotWorkpieceContact> extractWorkpieceContacts(
    const collision_detection::CollisionResult& col_res
){
    std::vector<RobotWorkpieceContact> out;
    for (const auto& [pair,contacts]: col_res.contacts){
        for (const auto& c: contacts){
            const bool robot_first = 
            c.body_type_1 == collision_detection::BodyTypes::ROBOT_LINK &&
            c.body_type_2 == collision_detection::BodyTypes::WORLD_OBJECT &&
            c.body_name_2 == "wk_workpiece_collision";
            
            const bool robot_second = 
            c.body_type_2== collision_detection::BodyTypes::ROBOT_LINK &&
            c.body_type_1 == collision_detection::BodyTypes::WORLD_OBJECT &&
            c.body_name_1 == "wk_workpiece_collision";

            if(!robot_first && !robot_second){
                continue;
            }
            RobotWorkpieceContact contact;
            contact.robot_link = robot_first? c.body_name_1 : c.body_name_2;
            contact.pos_world = c.pos;
            // because it goes from body 1 to body 2 
            contact.normal_world = robot_first? -c.normal : c.normal;
            contact.depth = c.depth;
            out.push_back(contact);

        }
    }
    return out;
}


struct CutDirectionSolution {
    std::string name;
    moveit::core::RobotStatePtr home;
    std::array<moveit::core::RobotStatePtr,4> chain;
};

struct CutSegment{
    // this struct is lke the glue to get from 2D profiles to 3D poses to robot states
    std::string name;
    hb_perception::ProfileCutFeatureType type = hb_perception::ProfileCutFeatureType::Unknown;
    
    std::vector<CutPathPoint> points;
    // Surface-path / normal-clearance tolerance; orientation-dependent TCP offsets are explicit.
    double standoff = 0.0; // Normal surface clearance, shared by cut start and end.
    double pos_tol = 0.003;
    double ang_tol = 0.5;

    // poses
    Eigen::Isometry3d approach_pose = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d start_pose = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d end_pose = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d retract_pose = Eigen::Isometry3d::Identity();

    moveit_msgs::msg::Constraints approach_constraints;
    moveit_msgs::msg::Constraints start_constraints;
    moveit_msgs::msg::Constraints end_constraints;
    moveit_msgs::msg::Constraints retract_constraints;


    //IK Solns

    moveit::core::RobotStatePtr approach_state;
    moveit::core::RobotStatePtr start_state;
    moveit::core::RobotStatePtr end_state;
    moveit::core::RobotStatePtr retract_state;
    // Independently solved branches from SRDF orientation postures. The nominal
    // Cartesian geometry and tolerances above remain authoritative.
    std::vector<CutDirectionSolution> direction_solutions;



};



struct CutProcessParams{

    double ignition_dwell_s = 0.5;
    double post_flow_s = 0.5;
    double cut_speed_m_s = 0.008;
    double flange_lead_in_m = 0.008;
    bool flange_back_cut_enabled = true;
    double flange_back_cut_m = 0.008;
    double flange_lead_out_m = 0.003;
    double flange_retry_extra_inboard_m = 0.001;
    double approach_vel_m_s = 0.01;
    double retract_vel_m_s = 0.05;
    double speed_tol_fraction = 0.05;

    bool require_torch_ready = true;

};


struct SegmentMotionPlan{

    moveit::planning_interface::MoveGroupInterface::Plan approach;
    moveit::planning_interface::MoveGroupInterface::Plan cut;
    moveit::planning_interface::MoveGroupInterface::Plan retract;
};

struct ExecutableCut{
    std::string name;
    moveit::planning_interface::MoveGroupInterface::Plan transit_in;
    SegmentMotionPlan process;
    // The next cut owns a direct inter-cut connection as its transit_in.
    // Present only for an explicit return to the initial/home state.
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> transit_out;
    CutProcessParams parameters;
    // Keep the monotonic surface traverse for geometric residual extraction.
    // The execution path can start inboard, reverse to the edge, then traverse.
    std::optional<SegmentMotionPlan> canonical_process;
    // Explicit phases distinguish loss on the initial back-cut from loss on
    // the forward traverse. The conditional retry is previewed/checked before
    // approval; it never backtracks and remains inside the retained feature.
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> flange_backtrack;
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> flange_forward;
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> flange_reentry_forward;
    double applied_flange_lead_in_m = 0.0;
    double applied_flange_back_cut_m = 0.0;
    double applied_flange_reentry_m = 0.0;
    bool flange_retry_used = false;
      // A recut interval owns one retry independently of the original flange
      // entry. Exhaustion is a process outcome, never cut-through evidence.
      bool residual_arc_retry = false, residual_retry_exhausted = false;
    bool retain_residual_exit = false;
    bool flange_tail_eligible = true;
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> flange_tail, flange_tail_return;
};

struct ExecutablePlan{
    std::string plan_id;
    std::string estimate_id;

    std::vector<ExecutableCut> cuts;
};

struct CollisionDebugEvent{
    std::string label;
    unsigned int sample = 0;
    unsigned int iter = 0;


    

    std::string strategy; // torch, body, accepted, rejected
    moveit::core::RobotState state;
    Eigen::Isometry3d nominal_tcp_pose;
    std::vector<RobotWorkpieceContact> contacts;
    CollisionDebugEvent(
        const moveit::core::RobotState& rob_state,
        const Eigen::Isometry3d& tcp):
        state(rob_state),
        nominal_tcp_pose(tcp){ }
};

struct CutPlan{
    std::string profile_name;
    std::vector<CutSegment> segments;

};

struct CutRequest{
    float standoff = 0.0f;
    float approach_dist = 0.05f;
    float retract_dist = 0.05f;
    float torch_diameter = 0.025f;
    double pos_tol = 0.003;
    double ang_tol = 0.03;
};

struct CutPlannerOptions {
    std::size_t max_pose_samples = 48;
    std::size_t feasible_samples = 4;
    std::size_t refinement_iterations = 8;
    double ik_timeout_s = 0.05;
    std::size_t waypoint_beam_width = 3;
    bool explore_ik_branches = true;
    double ik_consistency_rad = 2.0;
    double repair_joint_step_rad = 0.03;
    double repair_roll_step_rad = 0.15;
    std::vector<std::string> direction_seed_states{"cut_forward","cut_down","cut_up"};
    std::size_t direction_seed_pose_samples = 12;
};

// Shared by the geometric planner and offline branch/backtracking tests.
using ConstraintChain = std::array<moveit::core::RobotStatePtr, 4>;
using ConstraintExpander = std::function<std::vector<moveit::core::RobotStatePtr>(
    std::size_t, const moveit::core::RobotState&, std::size_t)>;
std::optional<ConstraintChain> searchConstraintChain(
    const moveit::core::RobotState& seed, const moveit::core::JointModelGroup* group,
    std::size_t width, std::size_t stage_budget, const ConstraintExpander& expand);

class CutPlanner{
    public: 

        CutPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            std::string plasma_link,
            CutPlannerOptions options = {}
        );



        std::optional<CutPlan> plan(
            const hb_robot_interfaces::msg::ProfileEstimate& estimate,
            const hb_perception::ProfileModel& profile,
            const CutRequest& request,
            const moveit::core::RobotState& start_state,
            const planning_scene::PlanningSceneConstPtr& p_scene

        ) const;

        std::optional<CutSegment> selectWebCandidate(
            std::vector<CutSegment>& candidates,
            const moveit::core::RobotState& start_state,
            const planning_scene::PlanningSceneConstPtr& p_scene
        ) const;



        using DebugVisCallback = std::function<void(const CutSegment&)>;
        void setDebugVisCallback(DebugVisCallback callback){
            debug_vis_callback_ = std::move(callback);
        }


        using CollisionDebugCallback = std::function<void(const CollisionDebugEvent&)>;
        void setCollisionDebugVisCallback(CollisionDebugCallback callback){
            collision_debug_vis_callback_ = std::move(callback);
        }

        moveit_msgs::msg::Constraints makeBoxConstraints(
            const CutSegment& segment,
            const double pos_tol, 
            const double ang_tol
        )const;
    private:
        CollisionDebugCallback collision_debug_vis_callback_;
        DebugVisCallback debug_vis_callback_;

        
        bool refineCollision(moveit::core::RobotState& candidate,
            const Eigen::Isometry3d& nominal_tcp_pose, double normal_clearance,
            const moveit_msgs::msg::Constraints& constraints,
            const collision_detection::CollisionResult& collision_state,
            const planning_scene::PlanningSceneConstPtr& p_scene) const;

        bool isCloseEnough(const moveit::core::RobotState& seed_state, const moveit::core::RobotState& candidate_state)const;

        
        double dq_cost(const moveit::core::RobotState& a, const moveit::core::RobotState& b)const;


        CutSegment makeSegment(
            const hb_perception::ProfileCutFeature& feature,
            const Eigen::Isometry3f& world_from_profile,
            const CutRequest request
        )const;

        float approachScore(const CutSegment& segment, const Eigen::Vector3f& tcp_pos)const;

        bool constraintsSatisfied(moveit::core::RobotState& trial,
    const moveit_msgs::msg::Constraints& constraints,
    const planning_scene::PlanningSceneConstPtr& p_scene)const;


        bool proposeJacobeanStep(moveit::core::RobotState& trial,
        std::vector<RobotWorkpieceContact>& contacts)const;
            
        moveit_msgs::msg::Constraints makePoseConstraints(
            const Eigen::Isometry3d nominal_pose,
            const double pos_tol, 
            const double ang_tol
        )const;


        Eigen::Isometry3d makeToolPose(
            const Eigen::Vector3f& position,
            const Eigen::Vector3f& tangent,
            const Eigen::Vector3f& surface_normal)const;
        

        std::vector<moveit::core::RobotStatePtr> sampleConstraints(
            const moveit_msgs::msg::Constraints& constraints,
            const Eigen::Isometry3d& nominal_pose, double normal_clearance,
            const moveit::core::RobotState& reference_state,
            const planning_scene::PlanningSceneConstPtr& p_scene,
            std::size_t budget) const;

        bool solveSegmentConstraints(CutSegment& segment, 
            const moveit::core::RobotState& seed_state, 
            const planning_scene::PlanningSceneConstPtr& p_scene) const;


        collision_detection::CollisionResult checkCol(const moveit::core::RobotState& state,
        const planning_scene::PlanningSceneConstPtr p_scene) const;

        bool solveSegmentIK(CutSegment &segment, const moveit::core::RobotState& seed_state) const;

        moveit::core::RobotModelConstPtr robot_model_;
        const moveit::core::JointModelGroup* joint_model_group_;
        std::string planning_group_;
        std::string plasma_link_;
        CutPlannerOptions options_;
    
};



}
