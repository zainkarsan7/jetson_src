#pragma once
#include <memory>
#include <functional>
#include <optional>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <hb_robot_skills/motion/exploration_types.hpp>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model/robot_model.h>
#include "hb_robot_perception/profile_types.hpp"
#include "hb_robot_perception/profile_observation_model.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include "moveit/kinematic_constraints/kinematic_constraint.h"
#include "moveit/kinematic_constraints/utils.h"
#include "moveit_msgs/msg/constraints.hpp"
#include <moveit/constraint_samplers/constraint_sampler_manager.h>
#include <moveit/constraint_samplers/default_constraint_samplers.h>
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/ik_seed_sampling.hpp"


namespace hb_robot_skills::motion{

static inline double dq_cost(const moveit::core::RobotState& a, const moveit::core::RobotState& b, const moveit::core::JointModelGroup* jmg){
                    const auto& joints = jmg->getActiveJointModels();
                    double cost = 0.0;
                    for (const auto * joint: joints){
                        const double d = joint->distance(a.getJointPositions(joint),b.getJointPositions(joint));
                        cost+= d*d; 
                    }
                    return cost;
                };

class NBVPlanner{
public:
NBVPlanner(moveit::core::RobotModelConstPtr robot_model,
std::string planning_group,
std::string camera_link);


double predictedCoverageGain(
    const ProfileInspectionRequest& request,
    const Eigen::Isometry3d& camera_pose,
    const hb_perception::ProfileObservationModel& observation)const;

std::optional<ProfileViewSolution> plan(
    const moveit::core::RobotState& start_state,
    const ProfileInspectionRequest& request,
    const hb_perception::ProfileObservationModel& observed_profile,
    const planning_scene::PlanningSceneConstPtr& p_scene
)const;

std::vector<ProfileViewCandidate> debugCandidates(
    const ProfileInspectionRequest& request,
    const hb_perception::ProfileMatch& profile_estimate) const;

private:

    moveit_msgs::msg::Constraints makePoseConstraints(
            const ProfileInspectionRequest& request,
            const ProfileViewCandidate candidate
        )const;
    
    bool sampleConstraint(const moveit_msgs::msg::Constraints& constraints,
        moveit::core::RobotState& state,
        const moveit::core::RobotState& reference_state,
        const planning_scene::PlanningSceneConstPtr& p_scene,
        const ProfileInspectionRequest& request
        )const;

    std::optional<ProfileViewSolution> solveViewConstraints(
        const moveit::core::RobotState& seed_state,
            const ProfileViewCandidate& candidate,
            const ProfileInspectionRequest& request,
            const planning_scene::PlanningSceneConstPtr& p_scene
        )const;

    std::vector<ProfileViewCandidate> generateCandidates(
        const ProfileInspectionRequest& request,
        const hb_perception::ProfileMatch& profile_estimate
    )const;

    double predictedInformationGain(
        const ProfileInspectionRequest& request,
        const ProfileViewSolution& solution,
        const hb_perception::ProfileObservationModel& observation
    )const;

    moveit::core::RobotModelConstPtr robot_model_;
    const moveit::core::JointModelGroup* joint_model_group_;

    std::string planning_group_;
    std::string camera_link_;

};


class ExplorationPlanner{

    public:
        struct SamplingResult {
            std::vector<ViewSolution> views;
            std::size_t candidates = 0, ik_attempts = 0, ik_failed = 0;
            std::size_t collision_rejected = 0, view_rejected = 0, joint_rejected = 0, duplicates = 0;
            std::size_t ik_no_solution = 0, joint_bounds_rejected = 0, feasibility_rejected = 0;
            std::size_t target_view_rejected = 0, solved_view_rejected = 0;
            std::string first_collision_pair;
            bool stopped = false;
        };
        struct SweepSamplingResult {
            SamplingResult stats;
            std::size_t continuation_failed = 0;
            // Each complete branch is indexed in the original station order.
            std::vector<std::vector<ViewSolution>> sweeps;
        };
        SweepSamplingResult sampleSweep(
            const std::vector<IKSeed>& seeds,
            const std::vector<Eigen::Isometry3d>& nominal_poses,
            const ExplorationRequest& request,
            const planning_scene::PlanningSceneConstPtr& scene,
            std::size_t max_solutions, double local_consistency, double station_joint_step,
            const std::function<bool(std::size_t, const Eigen::Isometry3d&)>& view_valid = {},
            const std::function<bool()>& stopped = {},
            const std::function<bool(std::size_t, const moveit::core::RobotState&)>& state_valid = {}) const;
            
        // The same sampler and IK implementation as solveView, retaining
        // multiple branches for a downstream route graph instead of one winner.
        SamplingResult sampleViews(
            const std::vector<moveit::core::RobotState>& seeds,
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request,
            const planning_scene::PlanningSceneConstPtr& scene,
            std::size_t max_solutions,
            const std::function<bool(const Eigen::Isometry3d&)>& view_valid = {},
            const std::function<bool()>& stopped = {}) const;
        /**
         * constructor for an inspection planner
         */
        ExplorationPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            std::string camera_link
        ); 
        
        /**
         * take the request configuration
         * plan a full set of view candidates 
         */
        ExplorationPlan plan(
            const moveit::core::RobotState& start_state,
            const ExplorationRequest& request
        ) const;
        /**
         * solve one view with all its candidates
         */
        std::optional<ViewSolution> solveView(
            const moveit::core::RobotState& seed_state,
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request)const;
         

    private:
        /**
         * from the request get the views in range x and y
         */
        std::vector<Eigen::Isometry3d> generateNominalViews(
            const ExplorationRequest& request
        )const; 
        /**
         * for each nominal view get the candidate samples
         */
        std::vector<ViewCandidate> generateCandidates(
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request
        )const;   
        /**
         * solve a candidate sample from current state
         */
        std::optional<ViewSolution> solveCandidate(
            const moveit::core::RobotState& seed_state,
            const ViewCandidate& candidate,
            const ExplorationRequest& request,
            bool* bounds_rejected = nullptr
        )const;
        /**
         * score the ik solution
         */
        double scoreSoln(
            const moveit::core::RobotState& state_from, 
            const moveit::core::RobotState& state_to
        ) const;

        moveit::core::RobotModelConstPtr robot_model_;
        const moveit::core::JointModelGroup* joint_model_group_;

        std::string planning_group_;
        std::string camera_link_;
};

}

