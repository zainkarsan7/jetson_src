#pragma once

#include <vector>
#include <functional>
#include <cstddef>
#include <optional>
#include <string>
#include <algorithm>


#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/move_group_interface/move_group_interface.h>

#include "hb_robot_skills/motion/cut_candidate_graph.hpp"

#include "hb_robot_skills/motion/cut_planner.hpp"
#include "hb_robot_skills/motion/cut_process_trajectory_generator.hpp"


namespace hb_robot_skills::motion{

struct TransitPlanningResult{
                bool success = false;
                std::vector<moveit::core::RobotStatePtr> states;
                double cost = 0.0;
            };


class CutGraphPlanner{
    public:
        

        using Plan = moveit::planning_interface::MoveGroupInterface::Plan;

        using TransitPlanner = std::function<std::optional<Plan>(const moveit::core::RobotState&, const moveit::core::RobotState&)>;

        using ProcessPlanner = std::function<std::optional<SegmentMotionPlan>(const CutSegment& segment, const ProcessCandidate& candidate)>;

        struct Statistics{
            std::size_t candidates_tested = 0;
            std::size_t process_failures = 0;
            std::size_t transit_in_failures = 0;
            std::size_t transit_out_failures = 0;
            std::size_t accepted_candidates = 0;
        };

        struct IndependentFeatureResult {
            std::string feature_id;
            std::optional<ExecutableCut> executable;
            std::string failure_reason;
        };

        struct IndependentPlanningResult {
            std::vector<IndependentFeatureResult> features;
            Statistics statistics;
            std::size_t successfulCount() const {
                return std::count_if(
                    features.begin(), features.end(),
                    [](const auto& f) {
                        return f.executable.has_value();
                    });
            }
        };


        struct Options{
            std::size_t max_candidates_per_segment = 24;
            double boundary_tol = 1e-3;
            std::string tcp_link; // set by the server for Cartesian path validation
            // false: optimize over direct AND home alternatives; true: force home.
            bool return_home_between_cuts = false;
            bool return_home_after_last_cut = true;
            double process_weight = 1.0;
            double transit_weight = 1.0;
            double preferred_joint_travel_rad = 1.57;
            double excess_travel_weight = 2.0;
            // Zero disables the hard per-joint travel limit for each transit.
            double max_transit_joint_travel_rad = 0.0;
        };

        struct CandidateGraphEntry{
            NodeId node_id;
            std::size_t segment_index;
            std::size_t candidate_index;

        };

        
        struct JointMotionMetrics
        {
            double total_travel = 0.0;
            double maximum_joint_travel = 0.0;
            double maximum_step = 0.0;
        };

        JointMotionMetrics jointMotionMetrics(const Plan& plan) const;

        CutGraphPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            TransitPlanner transit_planner,
            ProcessPlanner process_planner,
            Options options
        );


        IndependentPlanningResult planIndependent(
            const CutPlan& cut_plan,
            const std::vector<std::vector<ProcessCandidate>>&
                candidates_by_segment,
            const moveit::core::RobotState& home_state,
            const std::string& batch_id,
            const std::string& estimate_id);

        std::optional<ExecutablePlan> plan(
            const CutPlan& cut_plan, 
            const std::vector<std::vector<ProcessCandidate>>& candidates_by_segment,
            const moveit::core::RobotState& home_state,
            const std::string& plan_id,
            const std::string& estimate_id,
            const moveit::core::RobotState* initial_state = nullptr
        );

        const Statistics& statistics()const noexcept{
            return statistics_;
        };


    private:

        std::optional<moveit::core::RobotState> firstState(
            const Plan& plan
        )const;
        std::optional<moveit::core::RobotState> lastState(
            const Plan& plan
        )const;

        double trajectoryCost(const Plan& plan)const;
        double transitCost(const Plan& plan)const;
        double transitEstimate(const moveit::core::RobotState& from,
                               const moveit::core::RobotState& to, double endpoint_slack = 0.0)const;

        bool statesMatch(const moveit::core::RobotState& a,
        const moveit::core::RobotState& b)const;

        bool validateProcess(const CutSegment& segment, const ProcessCandidate& candidate,
        const SegmentMotionPlan& process)const;

        moveit::core::RobotModelConstPtr robot_model_;
        const moveit::core::JointModelGroup* joint_model_group_ = nullptr;
        CutCandidateGraph cut_candidate_graph_;
        std::string planning_group_;
        TransitPlanner transit_planner_;
        ProcessPlanner process_planner_;
        Options options_;
        Statistics statistics_;


};



}
