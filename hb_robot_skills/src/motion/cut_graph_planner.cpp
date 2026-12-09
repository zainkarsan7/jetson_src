#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/torch_axis_geometry.hpp"
#include "hb_robot_skills/motion/stopped_transit_join.hpp"


#include "hb_robot_skills/motion/cut_graph_planner.hpp"

#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <moveit/kinematic_constraints/kinematic_constraint.h>

namespace hb_robot_skills::motion{


    CutGraphPlanner::CutGraphPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            TransitPlanner transit_planner,
            ProcessPlanner process_planner,
            Options options
        ):
        robot_model_(std::move(robot_model)),
        planning_group_(std::move(planning_group)),
        transit_planner_(std::move(transit_planner)),
        process_planner_(std::move(process_planner)),
        options_(options){


            if(!robot_model_){
                throw std::invalid_argument("null robot model");
            }
            joint_model_group_ = robot_model_->getJointModelGroup(planning_group_);
            if(!joint_model_group_){
                throw std::invalid_argument("unknonw planning group");

            }
            if(!transit_planner_ || !process_planner_){
                throw std::invalid_argument("missing planning callback");

            }

            if(options_.max_candidates_per_segment == 0||
                !std::isfinite(options_.boundary_tol) || options_.boundary_tol <=0.0||
                !std::isfinite(options_.process_weight) || options_.process_weight <0.0||
                !std::isfinite(options_.transit_weight) || options_.transit_weight <0.0 ||
                !std::isfinite(options_.preferred_joint_travel_rad) || options_.preferred_joint_travel_rad < 0.0 ||
                !std::isfinite(options_.excess_travel_weight) || options_.excess_travel_weight < 0.0 ||
                !std::isfinite(options_.max_transit_joint_travel_rad) || options_.max_transit_joint_travel_rad < 0.0
            ){
               throw std::invalid_argument("inbalid options");

            }
        };

// double estimatedTransitCost(
//     const moveit::core::RobotState& from,
//     const moveit::core::RobotState& to,
//     const moveit::core::JointModelGroup* jmg)
// {
//     const auto* joints = jmg->getActiveJointModels();

//     double total = 0.0;
//     double maximum = 0.0;

//     for (const auto* joint : joints)
//     {
//         const double d = joint->distance(
//             from.getJointPositions(joint),
//             to.getJointPositions(joint));

//         total += d;
//         maximum = std::max(maximum, d);
//     }

//     return total + 2.0 * maximum;
// }

        CutGraphPlanner::IndependentPlanningResult
        CutGraphPlanner::planIndependent(
            const CutPlan& cut_plan,
            const std::vector<std::vector<ProcessCandidate>>&
                candidates_by_segment,
            const moveit::core::RobotState& home_state,
            const std::string& batch_id,
            const std::string& estimate_id)
        {

            statistics_ = {};

            if (!options_.return_home_after_last_cut) {
                throw std::logic_error(
                    "Independent planning requires "
                    "return_home_after_last_cut=true");
            }

            IndependentPlanningResult result;

            const auto accumulate = [&](const Statistics& s) {
                result.statistics.candidates_tested +=
                    s.candidates_tested;

                result.statistics.process_failures +=
                    s.process_failures;

                result.statistics.transit_in_failures +=
                    s.transit_in_failures;

                result.statistics.transit_out_failures +=
                    s.transit_out_failures;

                result.statistics.accepted_candidates +=
                    s.accepted_candidates;
            };

            
            
            
            const auto count = cut_plan.segments.size();

            if (count == 0 ||
                candidates_by_segment.size() != count) {
                throw std::invalid_argument(
        "CutGraphPlanner::planIndependent: segment count=" +
        std::to_string(count) +
        ", candidate vector count=" +
        std::to_string(candidates_by_segment.size()));
            }

            result.features.reserve(count);

            for (std::size_t i = 0; i < count; ++i) {
                const auto& segment = cut_plan.segments[i];

                IndependentFeatureResult feature;
                feature.feature_id = segment.name;

                if (candidates_by_segment[i].empty()) {
                    feature.failure_reason =
                        "No process candidates";
                    result.features.push_back(std::move(feature));
                    continue;
                }

                CutPlan single_plan;
                single_plan.profile_name = cut_plan.profile_name;
                single_plan.segments.push_back(segment);

                std::vector<std::vector<ProcessCandidate>>
                    single_candidates;

                single_candidates.push_back(
                    candidates_by_segment[i]);

                std::optional<ExecutablePlan> planned;
                try {
                    PlanningBudgetScope::check("independent feature planning");
                    planned = plan(single_plan, single_candidates, home_state,
                        batch_id + "/" + segment.name, estimate_id);
                } catch (const PlanningInterrupted& stopped) {
                    if (stopped.reason == PlanningInterrupted::Reason::Canceled) throw;
                    feature.failure_reason = stopped.what();
                    result.features.push_back(std::move(feature));
                    continue;
                }

                accumulate(statistics_);

                if (!planned || planned->cuts.size() != 1) {
                    feature.failure_reason =
                        "No complete home-to-home route";

                    result.features.push_back(std::move(feature));
                    continue;
                }

                const auto& cut = planned->cuts.front();

                if (!cut.transit_out) {
                    feature.failure_reason =
                        "Missing mandatory return-home transit";

                    result.features.push_back(std::move(feature));
                    continue;
                }

                const auto transit_start =
                    firstState(cut.transit_in);

                const auto return_end =
                    lastState(*cut.transit_out);

                if (!transit_start ||
                    !return_end ||
                    !statesMatch(*transit_start, home_state) ||
                    !statesMatch(*return_end, home_state)) {
                    feature.failure_reason =
                        "Home-state boundary mismatch";

                    result.features.push_back(std::move(feature));
                    continue;
                }

                feature.executable = cut;
                result.features.push_back(std::move(feature));
            }
            statistics_ = result.statistics;

            return result;
        }

        CutGraphPlanner::JointMotionMetrics
CutGraphPlanner::jointMotionMetrics(const Plan& plan) const
{
    moveit::core::RobotState reference(robot_model_);
    reference.setToDefaultValues();

    moveit::core::robotStateMsgToRobotState(
        plan.start_state_, reference);

    robot_trajectory::RobotTrajectory trajectory(
        robot_model_, planning_group_);

    trajectory.setRobotTrajectoryMsg(
        reference, plan.trajectory_);

    JointMotionMetrics metrics;

    const auto& active_joints =
        joint_model_group_->getActiveJointModels();

    for (const auto* joint : active_joints)
    {
        // This diagnostic assumes one variable per active joint,
        // as is typical for the UR10e arm group.
        if (joint->getVariableCount() != 1)
            continue;

        const std::string& variable =
            joint->getVariableNames().front();

        double joint_travel = 0.0;

        for (std::size_t i = 1;
             i < trajectory.getWayPointCount();
             ++i)
        {
            const auto& previous =
                trajectory.getWayPoint(i - 1);

            const auto& current =
                trajectory.getWayPoint(i);

            const double delta = std::abs(
                current.getVariablePosition(variable) -
                previous.getVariablePosition(variable));

            if (!std::isfinite(delta)) {
                metrics.total_travel = std::numeric_limits<double>::infinity();
                return metrics;
            }

            joint_travel += delta;

            metrics.maximum_step =
                std::max(metrics.maximum_step, delta);
        }

        metrics.total_travel += joint_travel;

        metrics.maximum_joint_travel = std::max(
            metrics.maximum_joint_travel,
            joint_travel);
    }

    return metrics;
}

        std::optional<moveit::core::RobotState> CutGraphPlanner::firstState(
            const Plan& plan
        )const{
            moveit::core::RobotState reference(robot_model_);
            reference.setToDefaultValues();

            moveit::core::robotStateMsgToRobotState(plan.start_state_,reference);
            robot_trajectory::RobotTrajectory trajectory(robot_model_,planning_group_);
            trajectory.setRobotTrajectoryMsg(reference,plan.trajectory_);
            if(trajectory.getWayPointCount()==0){
                return std::nullopt;
            }
            return trajectory.getFirstWayPoint();
        }
        std::optional<moveit::core::RobotState> CutGraphPlanner::lastState(
            const Plan& plan
        )const{
            moveit::core::RobotState reference(robot_model_);
            reference.setToDefaultValues();

            moveit::core::robotStateMsgToRobotState(plan.start_state_,reference);
            robot_trajectory::RobotTrajectory trajectory(robot_model_,planning_group_);
            trajectory.setRobotTrajectoryMsg(reference,plan.trajectory_);
            if(trajectory.getWayPointCount()==0){
                return std::nullopt;
            }
            return trajectory.getLastWayPoint();

        }



        double CutGraphPlanner::trajectoryCost(const Plan& plan)const{

            moveit::core::RobotState reference(robot_model_);
            reference.setToDefaultValues();

            moveit::core::robotStateMsgToRobotState(plan.start_state_,reference);
            robot_trajectory::RobotTrajectory trajectory(robot_model_,planning_group_);
            trajectory.setRobotTrajectoryMsg(reference,plan.trajectory_);

            double cost = 0.0;
            for (std::size_t i=1; i<trajectory.getWayPointCount(); i++){
                cost += trajectory.getWayPoint(i-1).distance(trajectory.getWayPoint(i),joint_model_group_);
            }
            return cost;

        }

        double CutGraphPlanner::transitEstimate(const moveit::core::RobotState& from,
                                                const moveit::core::RobotState& to, double endpoint_slack)const{
            double total = 0.0, maximum = 0.0;
            // Same commanded-position metric as jointMotionMetrics, including
            // actual winding for the arm's single-variable revolute joints.
            for (const auto* joint : joint_model_group_->getActiveJointModels()) {
                if (joint->getVariableCount() != 1) continue;
                const auto& name = joint->getVariableNames().front();
                const double travel = std::max(0.0, std::abs(to.getVariablePosition(name) - from.getVariablePosition(name)) - endpoint_slack);
                total += travel;
                maximum = std::max(maximum, travel);
            }
            const double excess = std::max(0.0, maximum - options_.preferred_joint_travel_rad);
            return total + 2.0 * maximum + options_.excess_travel_weight * excess * excess;
        }

        double CutGraphPlanner::transitCost(const Plan& plan)const{
            const auto metrics = jointMotionMetrics(plan);
            if (!std::isfinite(metrics.total_travel) ||
                (options_.max_transit_joint_travel_rad > 0.0 &&
                 metrics.maximum_joint_travel > options_.max_transit_joint_travel_rad))
                return std::numeric_limits<double>::infinity();
            const double excess = std::max(0.0, metrics.maximum_joint_travel - options_.preferred_joint_travel_rad);
            return metrics.total_travel + 2.0 * metrics.maximum_joint_travel +
                options_.excess_travel_weight * excess * excess;
        }

        bool CutGraphPlanner::statesMatch(const moveit::core::RobotState& a,
        const moveit::core::RobotState& b)const{
            if (a.distance(b,joint_model_group_) > options_.boundary_tol) return false;
            for (const auto& name : joint_model_group_->getVariableNames()) {
                const double delta = std::abs(a.getVariablePosition(name) - b.getVariablePosition(name));
                if (!std::isfinite(delta) || delta > options_.boundary_tol) return false;
            }
            return true;
        }

        bool CutGraphPlanner::validateProcess(const CutSegment& segment, const ProcessCandidate& candidate,
        const SegmentMotionPlan& process)const{

            if(!candidate.entry || !candidate.exit ||
                candidate.cut.empty()||
                !candidate.cut.front()||
                !candidate.cut.back()            
            ){
                return false;
            }
            const auto approach_first = firstState(process.approach);
            const auto approach_last = lastState(process.approach);

            const auto cut_first = firstState(process.cut);
            const auto cut_last = lastState(process.cut);

            const auto retract_first = firstState(process.retract);
            const auto retract_last = lastState(process.retract);

            if(!approach_first || 
                !approach_last ||
                !cut_first||
                !cut_last||
                !retract_first||
                !retract_last                 
            ){
                return false;
            }

            if(!statesMatch(*candidate.entry,*approach_first)){
                return false;
            }

            if(!statesMatch(*approach_last,*cut_first)){
                return false;
            }

            if(!statesMatch(*cut_last,*retract_first)){
                return false;
            }
            if(!statesMatch(*retract_last,*candidate.exit)){
                return false;
            }
            if(!statesMatch(*candidate.cut.front(),*cut_first)){
                return false;
            }
            if(!statesMatch(*candidate.cut.back(),*cut_last)){
                return false;
            }
            if (!options_.tcp_link.empty()) {
                if (!robot_model_->hasLinkModel(options_.tcp_link) ||
                    !std::isfinite(segment.pos_tol) || segment.pos_tol <= 0.0) return false;
                kinematic_constraints::KinematicConstraintSet orientation_check(robot_model_);
                moveit_msgs::msg::Constraints orientation_constraints;
                orientation_constraints.orientation_constraints = segment.start_constraints.orientation_constraints;
                const moveit::core::Transforms transforms(robot_model_->getModelFrame());
                if (!orientation_constraints.orientation_constraints.empty() &&
                    !orientation_check.add(orientation_constraints, transforms)) return false;
                const auto follows_line = [&](const Plan& plan, const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
                    moveit::core::RobotState reference(robot_model_);
                    reference.setToDefaultValues();
                    moveit::core::robotStateMsgToRobotState(plan.start_state_, reference);
                    robot_trajectory::RobotTrajectory trajectory(robot_model_, planning_group_);
                    trajectory.setRobotTrajectoryMsg(reference, plan.trajectory_);
                    const Eigen::Vector3d delta = b.translation() - a.translation();
                    for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
                        auto state = trajectory.getWayPoint(i);
                        state.update();
                        const auto equivalent=normalOffsetPoint(state.getGlobalLinkTransform(options_.tcp_link),
                            segment.start_pose.translation()-segment.standoff*segment.start_pose.linear().col(2),
                            segment.start_pose.linear().col(2));
                        if(!equivalent) return false;
                        const Eigen::Vector3d point=*equivalent;
                        if ((i == 0 && (point - a.translation()).norm() > segment.pos_tol) ||
                            (i + 1 == trajectory.getWayPointCount() && (point - b.translation()).norm() > segment.pos_tol))
                            return false;
                        const double t = delta.squaredNorm() > 1e-16 ?
                            std::clamp(delta.dot(point - a.translation()) / delta.squaredNorm(), 0.0, 1.0) : 0.0;
                        if (!orientation_check.decide(state).satisfied || !point.allFinite() || (point - a.translation() - t * delta).norm() > segment.pos_tol)
                            return false;
                    }
                    return true;
                };
                if (!follows_line(process.approach, segment.approach_pose, segment.start_pose) ||
                    !follows_line(process.cut, segment.start_pose, segment.end_pose) ||
                    !follows_line(process.retract, segment.end_pose, segment.retract_pose)) return false;
            }
            return true;
        }
        


std::optional<ExecutablePlan> CutGraphPlanner::plan(
    const CutPlan& cut_plan,
    const std::vector<std::vector<ProcessCandidate>>& candidates_by_segment,
    const moveit::core::RobotState& home_state,
    const std::string& plan_id, const std::string& estimate_id,
    const moveit::core::RobotState* initial_state)
{
    // The measured initial state need not equal the configured global home.
    const auto& start_state = initial_state ? *initial_state : home_state;
    statistics_ = {};
    const auto count = cut_plan.segments.size();
    if (!count || candidates_by_segment.size() != count) return std::nullopt;
    CutCandidateGraph graph;
    std::unordered_map<NodeId, CandidateGraphEntry> lookup;
    std::unordered_map<NodeId, SegmentMotionPlan> processes;
    std::unordered_map<EdgeId, Plan> transits;
    struct CachedTransit {
        moveit::core::RobotState from,to;
        std::optional<Plan> plan;
    };
    std::vector<CachedTransit> transit_cache;
    const auto cached_transit=[&](const auto& from,const auto& to)->std::optional<Plan> {
        for(const auto& cached:transit_cache)
            if(statesMatch(from,cached.from) && statesMatch(to,cached.to)) return cached.plan;
        auto planned=transit_planner_(from,to);
        transit_cache.push_back(CachedTransit{from,to,planned});
        return planned;
    };
    const auto start = graph.addNode(0, 0.0);
    std::vector<std::vector<NodeId>> layers(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& candidates = candidates_by_segment[i];
        std::set<std::string> directions;
        for(const auto& c:candidates) if(!c.direction_seed_name.empty()) directions.insert(c.direction_seed_name);
        const auto candidate_limit=std::max(options_.max_candidates_per_segment,directions.size());
        for (std::size_t j = 0; j < std::min(candidates.size(), candidate_limit); ++j) {
            const auto& c = candidates[j];
            if (!c.entry || !c.exit || c.cut.empty() || !c.cut.front() || !c.cut.back()) continue;
            const auto lower_distance = [&](const auto& a, const auto& b) {
                return std::max(0.0, a.distance(b, joint_model_group_) - 2.0 * options_.boundary_tol);
            };
            const double lower = lower_distance(*c.entry, *c.cut.front()) +
                lower_distance(*c.cut.front(), *c.cut.back()) + lower_distance(*c.cut.back(), *c.exit);
            const auto node = graph.addNode(2*i+1, options_.process_weight * lower);
            layers[i].push_back(node);
            lookup.emplace(node, CandidateGraphEntry{node, i, j});
        }
        if (layers[i].empty()) return std::nullopt;
    }
    const auto goal = graph.addNode(2*count+1, 0.0);
    const auto candidate = [&](NodeId n) -> const ProcessCandidate& {
        const auto& info = lookup.at(n);
        return candidates_by_segment[info.segment_index][info.candidate_index];
    };
    const auto connect = [&](NodeId from, NodeId to) {
        const auto& a = lookup.count(from) ? *candidate(from).exit :
            (from == start ? start_state : home_state);
        const auto& b = lookup.count(to) ? *candidate(to).entry : home_state;
        const double estimate = to == goal && !options_.return_home_after_last_cut ? 0.0 :
            options_.transit_weight * transitEstimate(a, b, 4.0 * options_.boundary_tol);
        graph.addEdge(from, to, estimate);
    };
    for (auto n : layers.front()) connect(start, n);
    for (std::size_t i = 1; i < count; ++i) {
        // Keep a home alternative at EVERY boundary. The home node has a
        // single exact robot configuration, so its inbound/outbound plans can
        // safely be shared across candidate pairs without changing ownership.
        const auto home = graph.addNode(2*i, 0.0);
        for (auto n : layers[i-1]) connect(n, home);
        for (auto n : layers[i]) connect(home, n);
        // Compatibility option: true forces the legacy home-only route;
        // false lets the graph compare direct versus two-leg home transits.
        if (!options_.return_home_between_cuts) {
            for (auto from : layers[i-1])
                for (auto to : layers[i]) connect(from, to);
        }
    }
    for (auto n : layers.back()) connect(n, goal);
    GraphRoute selected;
    while (true) {
        PlanningBudgetScope::check("cut candidate graph");
        auto route = graph.cheapestRoute(start, goal);
        if (!route.found()) return std::nullopt;
        bool changed = false;
        for (auto n : route.nodes) {
            if (!lookup.count(n) || processes.count(n)) continue;
            const auto& info = lookup.at(n);
            ++statistics_.candidates_tested;
            auto process = process_planner_(cut_plan.segments[info.segment_index], candidate(n));
            if (!process || !validateProcess(cut_plan.segments[info.segment_index], candidate(n), *process)) {
                ++statistics_.process_failures;
                for (const auto& edge : graph.edges())
                    if (edge.from == n || edge.to == n) graph.edge(edge.id).status = TransitStatus::Invalid;
            } else {
                graph.node(n).process_cost = options_.process_weight *
                    (trajectoryCost(process->approach) + trajectoryCost(process->cut) + trajectoryCost(process->retract));
                processes.emplace(n, std::move(*process));
            }
            changed = true;
            break;
        }
        if (changed) continue;
        for (auto id : route.edges) {
            auto& edge = graph.edge(id);
            if (edge.status == TransitStatus::Valid) continue;
            if (edge.to == goal && !options_.return_home_after_last_cut) {
                edge.actual_cost = 0.0;
                edge.status = TransitStatus::Valid; // logical terminal, no executable motion
                changed = true;
                break;
            }
            const auto from = lookup.count(edge.from) ? lastState(processes.at(edge.from).retract) :
                std::optional<moveit::core::RobotState>(edge.from == start ? start_state : home_state);
            const auto to = lookup.count(edge.to) ? firstState(processes.at(edge.to).approach) :
                std::optional<moveit::core::RobotState>(home_state);
            std::optional<Plan> transit;
            std::vector<moveit::core::RobotState> route_states;
            if(from && to) {
                route_states.push_back(*from);
                if(lookup.count(edge.from) && candidate(edge.from).direction_home)
                    route_states.push_back(*candidate(edge.from).direction_home);
                if(lookup.count(edge.to) && candidate(edge.to).direction_home)
                    route_states.push_back(*candidate(edge.to).direction_home);
                route_states.push_back(*to);
                // Named postures are real waypoints, not an assumed change of
                // start state. Every leg uses the existing collision-aware planner.
                bool valid=true;
                for(std::size_t leg=1;leg<route_states.size();++leg) {
                    PlanningBudgetScope::check("cut direction transit");
                    if(statesMatch(route_states[leg-1],route_states[leg])) continue;
                    auto part=cached_transit(route_states[leg-1],route_states[leg]);
                    const auto begin=part?firstState(*part):std::nullopt;
                    const auto end=part?lastState(*part):std::nullopt;
                    if(!part || !begin || !end || !statesMatch(*begin,route_states[leg-1]) ||
                        !statesMatch(*end,route_states[leg])) {valid=false;break;}
                    if(!transit) transit=*part;
                    else {
                        std::string error;
                        if(!transit->trajectory_.multi_dof_joint_trajectory.points.empty() ||
                           !part->trajectory_.multi_dof_joint_trajectory.points.empty() ||
                           !appendStoppedJointTrajectory(transit->trajectory_.joint_trajectory,
                               part->trajectory_.joint_trajectory,options_.boundary_tol,error)) {
                            std::cout << "[CUT SEED TRANSIT] join rejected: " << error << '\n';
                            valid=false;break;
                        }
                        transit->planning_time_+=part->planning_time_;
                    }
                }
                if(!valid) transit.reset();
                // Preserve the existing zero-distance transit behavior.
                if(valid && !transit) transit=cached_transit(*from,*to);
            }
            const auto first = transit ? firstState(*transit) : std::nullopt;
            const auto last = transit ? lastState(*transit) : std::nullopt;
            const double cost = transit ? transitCost(*transit) : std::numeric_limits<double>::infinity();
            if (!first || !last || !from || !to || !statesMatch(*first, *from) ||
                !statesMatch(*last, *to) || !std::isfinite(cost)) {
                edge.status = TransitStatus::Invalid;
                if (lookup.count(edge.to)) ++statistics_.transit_in_failures;
                else ++statistics_.transit_out_failures;
            } else {
                edge.actual_cost = options_.transit_weight * cost;
                edge.status = TransitStatus::Valid;
                transits.emplace(id, std::move(*transit));
            }
            changed = true;
            break;
        }
        if (changed) continue;
        selected = std::move(route);
        break;
    }
    ExecutablePlan result;
    result.plan_id = plan_id;
    result.estimate_id = estimate_id;
    for (std::size_t i = 1; i+1 < selected.nodes.size(); ++i) {
        const auto n = selected.nodes[i];
        if (!lookup.count(n)) continue;
        const auto& info = lookup.at(n);
        ExecutableCut cut;
        cut.name = cut_plan.segments[info.segment_index].name;
        // A direct candidate->candidate edge belongs ONLY to its destination.
        cut.transit_in = transits.at(selected.edges.at(i-1));
        cut.process = processes.at(n);
        if(!candidate(n).direction_seed_name.empty())
            std::cout << "[CUT SEED SELECTED] feature=" << cut.name
                      << " seed=" << candidate(n).direction_seed_name
                      << " planned adjustment included in transit_in/out\n";
        const auto incoming = selected.edges.at(i-1);
        std::cout << "[CUT GRAPH] " << cut.name << " transit_in="
                  << (lookup.count(graph.edge(incoming).from) ? "direct from previous retract" : "from initial/home state")
                  << " cost=" << graph.edge(incoming).actual_cost << '\n';
        const auto outgoing = selected.edges.at(i);
        if (!lookup.count(graph.edge(outgoing).to) && transits.count(outgoing)) {
            cut.transit_out = transits.at(outgoing);
            std::cout << "[CUT GRAPH] " << cut.name << " return_home cost="
                      << graph.edge(outgoing).actual_cost << '\n';
        }
        result.cuts.push_back(std::move(cut));
        ++statistics_.accepted_candidates;
    }

    for (const auto id : selected.edges) {
            const auto& edge = graph.edge(id);

            if (edge.status != TransitStatus::Valid)
                continue;

            const auto it = transits.find(id);
            if (it == transits.end())
                continue;  // Logical terminal edge, no trajectory.

            const auto m = jointMotionMetrics(it->second);

            std::cout
                << "[FINAL TRANSIT] edge=" << id
                << " total=" << m.total_travel
                << " max_joint=" << m.maximum_joint_travel
                << " cost=" << edge.actual_cost
                << '\n';
        }

    if (result.cuts.size() != count) return std::nullopt;
    return result;
}

} // namespace hb_robot_skills::motion
