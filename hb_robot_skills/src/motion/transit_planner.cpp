#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/ompl_simplification.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/guided_transit_bridge.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace hb_robot_skills::motion {

std::optional<MoveGroup::Plan> planGuidedPTP(
    MoveGroup& group,
    const rclcpp::Logger& logger,
    const moveit::core::RobotState& start_state,
    const moveit::core::RobotState& target_state,
    const TransitPlannerOptions& options,
    GuidedPTPDiagnostics* diagnostics)
{
    if (diagnostics) *diagnostics = {};
    using State = moveit::core::RobotState;
    using Plan = MoveGroup::Plan;
    using Trajectory = robot_trajectory::RobotTrajectory;
    using Clock = std::chrono::steady_clock;

    const auto started = Clock::now();

    const auto model = group.getRobotModel();
    if (!model || !options.scene)
        return std::nullopt;

    const std::string planning_group = group.getName();
    const auto* jmg = model->getJointModelGroup(planning_group);

    if (!jmg ||
        !model->hasLinkModel(options.guide_link) ||
        options.guided_max_waypoints == 0 ||
        options.guided_max_ik_calls == 0 ||
        options.guided_max_ptp_calls == 0 ||
        options.guided_check_step_rad <= 0.0 ||
        options.guided_joint_consistency_rad <= 0.0 ||
        options.guided_ik_timeout_s <= 0.0 ||
        options.guided_ptp_time_s <= 0.0 ||
        options.guided_lift_m <= 0.0 ||
        options.guided_lateral_m < 0.0 ||
        options.guided_position_tolerance_m < 0.0 ||
        options.guided_orientation_tolerance_rad < 0.0)
    {
        return std::nullopt;
    }

    const auto* link = model->getLinkModel(options.guide_link);
    const std::size_t dof = jmg->getVariableCount();

    // Keep this implementation focused on the usual
    // one-variable-per-joint manipulator configuration.
    if (dof == 0)
        return std::nullopt;

    unsigned ik_calls = 0;
    unsigned ptp_calls = 0;
    unsigned accepted_waypoints = 0;
    unsigned ik_no_solution=0, ik_branch_rejected=0, ik_state_invalid=0;
    unsigned ptp_failed=0, ptp_validation_rejected=0;
    std::set<std::string> ik_invalid_examples;

    // --------------------------------------------------
    // 1. Small local helpers
    // --------------------------------------------------

    const auto jointPositions =
        [&](const State& state)
    {
        std::vector<double> q;
        state.copyJointGroupPositions(jmg, q);
        return q;
    };

    const auto jointDifference =
        [&](const State& a, const State& b)
    {
        const auto qa = jointPositions(a);
        const auto qb = jointPositions(b);

        double maximum = 0.0;

        for (std::size_t i = 0; i < qa.size(); ++i)
        {
            // For bounded revolute joints this is the
            // actual variable difference. Continuous-joint
            // wraparound needs separate handling.
            maximum = std::max(
                maximum, std::abs(qa[i] - qb[i]));
        }

        return maximum;
    };

    const auto nearHome =
        [&](const State& state) -> bool
    {
        if (options.home_joints.size() != dof)
            return false;

        const auto q = jointPositions(state);

        for (std::size_t i = 0; i < dof; ++i)
        {
            if (!std::isfinite(q[i]) ||
                !std::isfinite(options.home_joints[i]) ||
                std::abs(q[i] - options.home_joints[i]) >
                    options.home_tolerance_rad)
            {
                return false;
            }
        }

        return true;
    };

    const auto tcpPose =
        [&](const State& state)
    {
        State copy(state);
        copy.update();
        return copy.getGlobalLinkTransform(link);
    };

    // The planning scene is the collision authority.
    // This function does not alter its allowed-collision matrix.
    const auto validState =
        [&](const State& state) -> bool
    {
        return state.satisfiesBounds(jmg) &&
               !options.scene->isStateColliding(
                   state, planning_group);
    };

    // Additional interpolation check, including states
    // between the waypoints returned by Pilz.
    const auto validEdge =
        [&](const State& a, const State& b) -> bool
    {
        if (!validState(a) || !validState(b))
            return false;

        const double distance = jointDifference(a, b);

        if (!std::isfinite(distance))
            return false;

        const unsigned steps = std::max(
            1u,
            static_cast<unsigned>(
                std::ceil(
                    distance /
                    options.guided_check_step_rad)));

        State interpolated(a);

        for (unsigned i = 1; i < steps; ++i)
        {
            const double t =
                static_cast<double>(i) / steps;

            a.interpolate(b, t, interpolated);
            interpolated.update();

            if (!validState(interpolated))
                return false;
        }

        return true;
    };

    const auto validTrajectory =
        [&](const Plan& plan,
            const State& expected_from,
            const State& expected_to) -> bool
    {
        Trajectory trajectory(model, planning_group);

        trajectory.setRobotTrajectoryMsg(
            expected_from, plan.trajectory_);

        if (trajectory.getWayPointCount() < 2)
            return false;

        if (jointDifference(
                trajectory.getFirstWayPoint(),
                expected_from) > 1e-3 ||
            jointDifference(
                trajectory.getLastWayPoint(),
                expected_to) > 1e-3)
        {
            return false;
        }

        for (std::size_t i = 0;
             i < trajectory.getWayPointCount(); ++i)
        {
            if (!validState(trajectory.getWayPoint(i)))
                return false;

            if (i > 0 &&
                !validEdge(
                    trajectory.getWayPoint(i - 1),
                    trajectory.getWayPoint(i)))
            {
                return false;
            }
        }

        return true;
    };

    const auto tryPTP =
        [&](const State& from,
            const State& to) -> std::optional<Plan>
    {
        if (ptp_calls >= options.guided_max_ptp_calls)
            return std::nullopt;

        ++ptp_calls;

        group.clearPoseTargets();
        group.clearPathConstraints();

        group.setStartState(from);

        if (!group.setJointValueTarget(to))
            return std::nullopt;

        group.setPlanningPipelineId(
            "pilz_industrial_motion_planner");

        group.setPlannerId("PTP");
        group.setPlanningTime(options.guided_ptp_time_s);
        group.setNumPlanningAttempts(1);

        group.setMaxVelocityScalingFactor(
            options.velocity_scaling);

        group.setMaxAccelerationScalingFactor(
            options.acceleration_scaling);

        Plan plan;

        if ((options.request_plan ? options.request_plan(group,plan) : group.plan(plan)) !=
            moveit::core::MoveItErrorCode::SUCCESS)
        {
            ++ptp_failed;
            return std::nullopt;
        }

        if (!validTrajectory(plan, from, to)) {
            ++ptp_validation_rejected;
            return std::nullopt;
        }

        return plan;
    };

    // --------------------------------------------------
    // 2. Seed-constrained, loosely sampled IK
    // --------------------------------------------------

    const auto solveIK =
    [&](const State& seed,
        const State& opposite,
        const Eigen::Isometry3d& nominal)
        -> std::optional<State>
{
    const std::array<Eigen::Vector3d, 7> offsets{{
        { 0.0,  0.0,  0.0},
        { 1.0,  0.0,  0.0},
        {-1.0,  0.0,  0.0},
        { 0.0,  1.0,  0.0},
        { 0.0, -1.0,  0.0},
        { 0.0,  0.0,  1.0},
        { 0.0,  0.0, -1.0}
    }};

    const std::array<Eigen::Vector3d, 7> rotations{{
        { 0.0,  0.0,  0.0},
        { 1.0,  0.0,  0.0},
        {-1.0,  0.0,  0.0},
        { 0.0,  1.0,  0.0},
        { 0.0, -1.0,  0.0},
        { 0.0,  0.0,  1.0},
        { 0.0,  0.0, -1.0}
    }};

    // Per-joint limits if provided, otherwise uniform.
    std::vector<double> consistency(
        dof, options.guided_joint_consistency_rad);

    if (!options.guided_joint_limits_rad.empty())
    {
        if (options.guided_joint_limits_rad.size() != dof)
            return std::nullopt;

        consistency = options.guided_joint_limits_rad;
    }

    for (double limit : consistency)
    {
        if (!std::isfinite(limit) || limit <= 0.0)
            return std::nullopt;
    }

    constexpr unsigned attempts_per_pose = 13;
    std::optional<State> best;
    double best_score = std::numeric_limits<double>::infinity();
    for (unsigned k = 0;
         k < attempts_per_pose &&
         ik_calls < options.guided_max_ik_calls;
         ++k)
    {
        Eigen::Isometry3d pose = nominal;

        if (k > 0 && k <= 6)
        {
            const auto& axis = rotations[k];

            pose.linear() =
                nominal.linear() *
                Eigen::AngleAxisd(
                    options.guided_orientation_tolerance_rad,
                    axis).toRotationMatrix();
        }
        else if (k > 6)
        {
            pose.translation() +=
                options.guided_position_tolerance_m *
                offsets[k - 6];
        }

        State candidate(seed);

        ++ik_calls;

        // MoveIt still performs all the IK solving.
        if (!candidate.setFromIK(
                jmg,
                pose,
                options.guide_link,
                consistency,
                options.guided_ik_timeout_s))
        {
            ++ik_no_solution;
            continue;
        }

        candidate.update();
        
        // Independently enforce the seed-relative
        // joint displacement limits.
        const auto seed_q = jointPositions(seed);
        const auto candidate_q = jointPositions(candidate);

        bool acceptable = true;

        for (std::size_t j = 0; j < dof; ++j)
        {
            const double delta =
                std::abs(candidate_q[j] - seed_q[j]);

            if (!std::isfinite(delta) ||
                delta > consistency[j] + 1e-4)
            {
                acceptable = false;
                break;
            }
        }

        if (!acceptable) {
            ++ik_branch_rejected;
            continue;
        }

        if (!validState(candidate)) {
            ++ik_state_invalid;
            if(ik_invalid_examples.size()<3) {
                std::string failure;
                checkedStationaryState(candidate,options.scene,planning_group,failure);
                ik_invalid_examples.insert(failure);
            }
            continue;
        }

        const double score = jointDifference(candidate, opposite);

        if (score < best_score)
        {
            best_score = score;
            best = std::move(candidate);
        }

       
    }

    return best;
};

    // --------------------------------------------------
    // 3. Endpoint-aware lifted-midpoint sampling
    // --------------------------------------------------

    const bool from_home = nearHome(start_state);
    const bool to_home = nearHome(target_state);

    if (from_home && to_home)
        return std::nullopt;

    if (!validState(start_state) ||
        !validState(target_state))
    {
        RCLCPP_WARN(
            logger,
            "[GUIDED PTP] Invalid start or target state");
        return std::nullopt;
    }

    // The endpoint directions are recomputed as the
    // greedy frontiers advance.
    //
    // The home rule uses the non-home TCP's orientation.
    // The +/- convention must match the actual tool frame.
    const auto sampleBridge =
        [&](const State& from,
            const State& to,
            unsigned sample_index)
            -> Eigen::Vector3d
    {
        const auto A = tcpPose(from);
        const auto B = tcpPose(to);

        Eigen::Vector3d da =
            A.linear().col(2).normalized();

        Eigen::Vector3d db =
            B.linear().col(2).normalized();

        if (from_home)
            da = -db;

        if (to_home)
            db = -da;

        // Try the central midpoint first, then bias
        // slightly toward either endpoint.
        const auto factors=guidedSampleFactors(sample_index,options.guided_interleave_lateral_samples);
        const double alpha=factors.alpha;
        const double lift=options.guided_lift_m*factors.lift;

        const Eigen::Vector3d lifted_a =
            A.translation() + lift * da;

        const Eigen::Vector3d lifted_b =
            B.translation() + lift * db;

        Eigen::Vector3d sample =
            (1.0 - alpha) * lifted_a +
            alpha * lifted_b;

        // Lateral offset is perpendicular to the bridge.
        Eigen::Vector3d bridge =
            B.translation() - A.translation();

        Eigen::Vector3d outward = da + db;

        if (outward.norm() < 1e-6)
            outward = da;

        Eigen::Vector3d lateral =
            bridge.cross(outward);

        if (lateral.norm() > 1e-6)
        {
            lateral.normalize();

            sample +=
                factors.lateral * options.guided_lateral_m * lateral;
        }

        return sample;
    };

    // --------------------------------------------------
    // 4. Greedy bidirectional growth
    // --------------------------------------------------

    State front(start_state);
    State back(target_state);

    // Segments in travel order:
    // start -> front
    // back  -> target
    std::deque<Plan> front_legs;
    std::deque<Plan> back_legs;

    // A successful leg is kept only when the corresponding
    // frontier is advanced.
    //
    // The next iteration tries to connect the two frontiers.
    std::optional<Plan> bridge_leg;

    unsigned sample_index = 0;
    unsigned stagnant_samples = 0;

    const auto remainingBudget = [&]() {
        return ik_calls < options.guided_max_ik_calls &&
               ptp_calls < options.guided_max_ptp_calls;
    };

    while (remainingBudget())
{
    // First try connecting the existing frontiers.
    if (auto direct = tryPTP(front, back))
    {
        bridge_leg = std::move(direct);
        break;
    }

    if (accepted_waypoints >=
        options.guided_max_waypoints)
    {
        break;
    }

    const Eigen::Vector3d position =
        sampleBridge(front, back, sample_index++);

    const bool prefer_front =
        accepted_waypoints % 2 == 0;

    bool advanced = false;

    for (unsigned side = 0; side < 2; ++side)
    {
        const bool grow_front =
            side == 0 ? prefer_front : !prefer_front;

        const State& seed =
            grow_front ? front : back;

        Eigen::Isometry3d pose = tcpPose(seed);
        pose.translation() = position;

        /////////////////////
        const Eigen::Quaterniond q_seed(tcpPose(seed).linear());
        const Eigen::Quaterniond q_other(
            tcpPose(grow_front ? back : front).linear());

        pose.linear() =
            q_seed.slerp(0.5, q_other).normalized().toRotationMatrix();
        /////////////////////
        auto middle = solveIK(seed, grow_front ? back : front, pose);

        if (!middle)
            continue;

        const double before =
            jointDifference(front, back);

        const double from_distance =
            jointDifference(*middle, front);

        const double to_distance =
            jointDifference(*middle, back);

        if (from_distance < 0.03 ||
            to_distance < 0.03)
        {
            continue;
        }

        // Try both connections before advancing.
        auto left = tryPTP(front, *middle);
        auto right = tryPTP(*middle, back);

        // Both legs work: complete the path.
        if (left && right)
        {
            front_legs.push_back(std::move(*left));
            bridge_leg = std::move(*right);
            break;
        }

        constexpr double max_regression_rad = 0.15;

        bool grew_front = false;

        if (left &&
            to_distance <= before + max_regression_rad)
        {
            front_legs.push_back(std::move(*left));
            front = std::move(*middle);

            ++accepted_waypoints;
            advanced = true;
            grew_front = true;
        }
        else if (right &&
                 from_distance <= before + max_regression_rad)
        {
            back_legs.push_front(std::move(*right));
            back = std::move(*middle);

            ++accepted_waypoints;
            advanced = true;
            grew_front = false;
        }

        if (!advanced)
            continue;

        RCLCPP_INFO(
            logger,
            "[GUIDED PTP] advanced=%s waypoints=%u "
            "IK=%u PTP=%u remaining_joint=%.3f",
            grew_front ? "front" : "back",
            accepted_waypoints,
            ik_calls,
            ptp_calls,
            jointDifference(front, back));

        break;
    }

    // The inner break above only exits the for loop.
    if (bridge_leg)
        break;

    if (advanced)
    {
        stagnant_samples = 0;
    }
    else
    {
        ++stagnant_samples;

        if (stagnant_samples >= 12)
            break;
    }
}
    const auto assemble = [&](const Plan& bridge) -> std::optional<Plan> {
        std::vector<Plan> segments(front_legs.begin(), front_legs.end());
        segments.push_back(bridge);
        segments.insert(segments.end(), back_legs.begin(), back_legs.end());
        std::string error;
        auto result = assembleGuidedTransit(start_state, target_state, planning_group,
            segments, options.velocity_scaling, options.acceleration_scaling,
            [&](const Plan& candidate) {
                return validTrajectory(candidate, start_state, target_state) &&
                    (!options.validate || options.validate(candidate));
            }, error);
        if (!result)
            RCLCPP_WARN(logger, "[GUIDED ASSEMBLY] rejected predicate=%s", error.c_str());
        return result;
    };

    std::optional<Plan> result;
    std::string bridge_planner;
    if (bridge_leg) result = assemble(*bridge_leg);
    if (!bridge_leg && options.guided_sampling_bridge_enabled &&
        (!front_legs.empty() || !back_legs.empty())) {
        RCLCPP_INFO(logger,
            "[GUIDED BRIDGE] retaining front_legs=%zu back_legs=%zu remaining_joint=%.3f; PTP exhausted IK=%u PTP=%u",
            front_legs.size(), back_legs.size(), jointDifference(front, back), ik_calls, ptp_calls);
        result = selectGuidedSamplingBridge(front_legs.size()+back_legs.size(),
            [&](const GuidedBridgePlanner& choice) -> std::optional<Plan> {
                const double time_s = PlanningBudgetScope::slice(choice.time_s, "guided sampling bridge");
                group.clearPoseTargets();
                group.clearPathConstraints();
                group.setStartState(front);
                if (!group.setJointValueTarget(back)) return {};
                group.setPlanningPipelineId("ompl");
                group.setPlannerId(choice.id);
                group.setPlanningTime(time_s);
                group.setNumPlanningAttempts(choice.attempts);
                group.setMaxVelocityScalingFactor(options.velocity_scaling);
                group.setMaxAccelerationScalingFactor(options.acceleration_scaling);
                const auto attempt_started = Clock::now();
                Plan bridge;
                const auto code = options.request_plan ? options.request_plan(group, bridge) : group.plan(bridge);
                PlanningBudgetScope::check("guided sampling bridge result");
                if(code==moveit::core::MoveItErrorCode::SUCCESS) {
                  auto bridge_options=options;
                  // Whole-route allowances are applied by assemble(), not to
                  // this middle leg in isolation.
                  bridge_options.validate={};
                  bridge=simplifyOmplTransit(bridge,planning_group,bridge_options,logger);
                }
                const bool valid = code == moveit::core::MoveItErrorCode::SUCCESS &&
                    validTrajectory(bridge, front, back);
                RCLCPP_INFO(logger,
                    "[GUIDED BRIDGE TRY] planner=ompl/%s code=%d valid=%d elapsed_s=%.3f remaining_joint=%.3f scene=retained",
                    choice.id, code.val, int(valid),
                    std::chrono::duration<double>(Clock::now()-attempt_started).count(), jointDifference(front, back));
                if (!valid) return {};
                return bridge;
            }, [&](const Plan& bridge) {
                auto whole = assemble(bridge);
                if (whole) RCLCPP_INFO(logger, "[GUIDED BRIDGE ROUTE] whole_route_cost=%.3f points=%zu",
                    guidedRouteCost(*whole), whole->trajectory_.joint_trajectory.points.size());
                return whole;
            }, bridge_planner,options.guided_bridge_rrtconnect_time_s,options.guided_bridge_bitrrt_time_s);
    }
    if (!result) {
        RCLCPP_INFO(logger, "[GUIDED PTP] failed waypoints=%u IK=%u PTP=%u retained_front=%zu retained_back=%zu bridge_repair=%d",
            accepted_waypoints, ik_calls, ptp_calls, front_legs.size(), back_legs.size(),
            int(options.guided_sampling_bridge_enabled));
        const char* stop_reason=ik_calls>=options.guided_max_ik_calls ? "ik_budget" :
            ptp_calls>=options.guided_max_ptp_calls ? "ptp_budget" :
            accepted_waypoints>=options.guided_max_waypoints ? "waypoint_budget" :
            stagnant_samples>=12 ? "stagnation" : "route_validation";
        RCLCPP_INFO(logger,
            "[GUIDED SEARCH] stop=%s positions=%u ik_no_solution=%u ik_branch_rejected=%u ik_state_invalid=%u "
            "ptp_failed=%u ptp_validation_rejected=%u limits={IK:%u PTP:%u waypoints:%u} elapsed_s=%.3f",
            stop_reason,sample_index,ik_no_solution,ik_branch_rejected,ik_state_invalid,ptp_failed,ptp_validation_rejected,
            options.guided_max_ik_calls,options.guided_max_ptp_calls,options.guided_max_waypoints,
            std::chrono::duration<double>(Clock::now()-started).count());
        for(const auto& failure:ik_invalid_examples)
            RCLCPP_INFO(logger,"[GUIDED IK REJECTION] predicate=%s",failure.c_str());
        return {};
    }
    result->planning_time_ = std::chrono::duration<double>(Clock::now()-started).count();
    if (diagnostics) {
        diagnostics->sampling_bridge_used = !bridge_planner.empty();
        diagnostics->bridge_planner = bridge_planner;
    }
    RCLCPP_INFO(logger,
        "[GUIDED PTP] SUCCESS mode=%s bridge=%s waypoints=%u segments=%zu IK=%u PTP=%u trajectory_points=%zu time=%.3fs",
        bridge_planner.empty() ? "ptp" : "ptp_with_ompl_bridge",
        bridge_planner.empty() ? "PTP" : bridge_planner.c_str(), accepted_waypoints,
        front_legs.size()+1+back_legs.size(), ik_calls, ptp_calls,
        result->trajectory_.joint_trajectory.points.size(), result->planning_time_);
    return result;
}
    

std::optional<MoveGroup::Plan> planTransit(
    MoveGroup& group, const rclcpp::Logger& logger,
    const moveit::core::RobotState& start_state, const moveit::core::RobotState& target_state,
    const TransitPlannerOptions& options){

    using Plan = MoveGroup::Plan;

    static std::atomic<uint64_t> request_sequence{0};
    const auto request_id=++request_sequence;
    struct Metrics {
        double total = 0.0;
        double max_joint = 0.0;
        double max_step = 0.0;
        double cost = std::numeric_limits<double>::infinity();
    };


    struct PlannerChoice {
        const char* pipeline;
        const char* planner;
        double time_s;
        int planning_attempts;
    };

   constexpr PlannerChoice fallback[] = {
        {"ompl", "RRTConnectkConfigDefault", 2.0, 1},
        {"ompl", "BiTRRTkConfigDefault",    3.0, 3},
        {"ompl", "APSConfigDefault",        5.0, 1},
        {"ompl", "LBKPIECEkConfigDefault",  3.0, 2},
        {"ompl", "LazyPRMkConfigDefault",   3.0, 2},
        {"ompl", "RRTstarkConfigDefault",   5.0, 2},
    };

    //////////////////////////////////////////////////
    // MAKE A LOCAL SCENE COPY TO PLAN AGAINST, PAD THE TORCH LINK
    //////////////////////////////////////////////////
    // planning_scene::PlanningScenePtr transit_scene =
    // options.scene->diff();

    // transit_scene->decoupleParent();

    // constexpr double padding_m = 0.010;

    // auto* collision_env =
    //     transit_scene->getCollisionEnvNonConst();

    // collision_env->setLinkPadding(
    //     "ur10e_torch_link", padding_m);

    // collision_env->setLinkPadding(
    //     "ur10e_bracket_link", padding_m);

    //////////////////////////////////////////////////

    // Match CutGraphPlanner::transitCost().
    constexpr double preferred_travel = 1.0;
    constexpr double excess_weight = 8.0;

    // Quality triggers, not hard safety constraints.
    constexpr double good_cost = 75.0;
    constexpr double good_max_joint =3.5;


    const auto score = [&](const Plan& plan)
        -> std::optional<Metrics>
    {
        // A planner reporting SUCCESS does not authorize a colliding path.
        // Reject inside selection so guided PTP/OMPL can repair the connection.
        std::string failure;
        if (options.scene && !checkedJointPath(plan.trajectory_, options.scene,
                group.getName(), failure, options.guided_check_step_rad)) {
            RCLCPP_WARN(logger,"[TRANSIT CANDIDATE REJECT] predicate=%s; trying remaining planners",failure.c_str());
            return std::nullopt;
        }
        if (options.validate && !options.validate(plan)) return std::nullopt;
        const auto& jt = plan.trajectory_.joint_trajectory;

        if (jt.points.empty() || jt.joint_names.empty())
            return std::nullopt;

        const auto& first = jt.points.front().positions;
        const auto& last = jt.points.back().positions;

        if (first.size() != jt.joint_names.size() ||
            last.size() != jt.joint_names.size())
            return std::nullopt;

        Metrics m;

        for (std::size_t j = 0; j < jt.joint_names.size(); ++j) {
            const auto& name = jt.joint_names[j];
            const auto& variables = start_state.getVariableNames();
            if (std::find(variables.begin(), variables.end(), name) == variables.end())
                return std::nullopt;

            // Reject a trajectory whose actual endpoints do not
            // match the requested joint configurations.
            const double endpoint_tol = 1e-3;

            const double q_start = start_state.getVariablePosition(name);
            const double q_goal  = target_state.getVariablePosition(name);

            if (!std::isfinite(first[j]) ||
                !std::isfinite(last[j]) ||
                !std::isfinite(q_start) ||
                !std::isfinite(q_goal) ||
                std::abs(first[j] - q_start) > endpoint_tol ||
                std::abs(last[j] - q_goal) > endpoint_tol)
            {
                return std::nullopt;
            }

            double travel = 0.0;

            for (std::size_t i = 1; i < jt.points.size(); ++i) {
                const auto& prev = jt.points[i - 1].positions;
                const auto& curr = jt.points[i].positions;

                if (prev.size() != jt.joint_names.size() ||
                    curr.size() != jt.joint_names.size())
                    return std::nullopt;

                const double delta =
                    std::abs(curr[j] - prev[j]);

                if (!std::isfinite(delta))
                    return std::nullopt;

                travel += delta;
                m.max_step = std::max(m.max_step, delta);
            }

            m.total += travel;
            m.max_joint = std::max(m.max_joint, travel);
        }

        const double excess =
            std::max(0.0, m.max_joint - preferred_travel);

        m.cost = m.total
            + 2.0 * m.max_joint
            + excess_weight * excess * excess;

        if (!std::isfinite(m.cost))
            return std::nullopt;

        return m;
    };

    std::optional<Plan> best;
    Metrics best_metrics;
    std::string best_planner;
    int successful = 0;
    int attempts = 0;
    bool compare_repaired_route = false;

    const auto tryPlanner = [&](const std::string& pipeline,
                                const std::string& planner,
                                double planning_time,
                                unsigned int planning_attempts = 1
                            ) -> bool
    {

        ++attempts;

        group.clearPoseTargets();
        group.clearPathConstraints();

        group.setStartState(start_state);
        if (!group.setJointValueTarget(target_state))
            return false;

        group.setPlanningPipelineId(pipeline);
        group.setPlannerId(planner);
        group.setPlanningTime(planning_time);

        group.setMaxVelocityScalingFactor(options.velocity_scaling);
        group.setMaxAccelerationScalingFactor(options.acceleration_scaling);
        group.setNumPlanningAttempts(planning_attempts);
        const auto t0 = std::chrono::steady_clock::now();

        Plan candidate;
        const auto result = options.request_plan ? options.request_plan(group,candidate) : group.plan(candidate);

        const double elapsed_s =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0).count();

        if (result != moveit::core::MoveItErrorCode::SUCCESS) {
            if (compare_repaired_route) RCLCPP_INFO(logger,
                "[TRANSIT COMPARE] direct=%s/%s code=%d result=planning_failed",
                pipeline.c_str(), planner.c_str(), result.val);
            RCLCPP_INFO(
                logger,
                "[TRANSIT TRY] request=%llu planner=%s/%s result=planning_failed code=%d elapsed_s=%.3f budget_s=%.3f",
                static_cast<unsigned long long>(request_id),pipeline.c_str(),planner.c_str(),result.val,elapsed_s,planning_time);
            return false;
        }

        if(pipeline=="ompl") candidate=simplifyOmplTransit(candidate,group.getName(),options,logger);
        auto metrics = score(candidate);

        if (!metrics) {
            if (compare_repaired_route) RCLCPP_INFO(logger,
                "[TRANSIT COMPARE] direct=%s/%s result=validation_rejected",
                pipeline.c_str(), planner.c_str());
            RCLCPP_WARN(
                logger,
                "[TRANSIT TRY] request=%llu planner=%s/%s result=validation_rejected elapsed_s=%.3f; fallback eligible",
                static_cast<unsigned long long>(request_id),pipeline.c_str(),planner.c_str(),elapsed_s);
            return false;
        }

        RCLCPP_INFO(
            logger,
            "[TRANSIT TRY] request=%llu planner=%s/%s result=valid cost=%.2f max_joint=%.3f elapsed_s=%.3f budget_s=%.3f",
            static_cast<unsigned long long>(request_id),pipeline.c_str(),planner.c_str(),
            metrics->cost,metrics->max_joint,elapsed_s,planning_time);

        ++successful;
        if (compare_repaired_route) RCLCPP_INFO(logger,
            "[TRANSIT COMPARE] direct=%s/%s cost=%.3f max_joint=%.3f best_before=%.3f",
            pipeline.c_str(), planner.c_str(), metrics->cost, metrics->max_joint, best_metrics.cost);

        if (!best || metrics->cost < best_metrics.cost) {
            best = std::move(candidate);
            best_metrics = *metrics;
            best_planner = pipeline + "/" + planner;
        }

        return true;
    };

    const auto goodEnough = [&]() {
        return best &&
            best_metrics.cost <= good_cost &&
            best_metrics.max_joint <= good_max_joint;
    };

    // 1. Fast, deterministic joint-space motion.
    tryPlanner("pilz_industrial_motion_planner", "PTP", options.direct_ptp_time_s,1);
    if (!goodEnough() && options.guided_ptp_enabled)
        {
            GuidedPTPDiagnostics guided_info;
            auto guided = planGuidedPTP(
                group,
                logger,
                start_state,
                target_state,
                options, &guided_info);

            if (guided)
            {
                // A repaired guided route can retain an unnecessarily high
                // lifted waypoint even after its OMPL bridge was shortened.
                // These are transit guides, not mandatory process waypoints:
                // simplify the assembled route before comparing its cost.
                if(guided_info.sampling_bridge_used) {
                    RCLCPP_INFO(logger,"[OMPL SIMPLIFY SCOPE] assembled_guided_route; intermediate_guides=optional endpoints=fixed");
                    *guided=simplifyOmplTransit(*guided,group.getName(),options,logger);
                }
                auto metrics = score(*guided);
                compare_repaired_route = metrics && guided_info.sampling_bridge_used;
                if(metrics)
                    RCLCPP_INFO(
                    logger,
                    "[TRANSIT DEBUG] guided ptp"
                    "total=%.3f max_joint=%.3f max_step=%.3f "
                    "cost=%.2f",
                    metrics->total,
                    metrics->max_joint,
                    metrics->max_step,
                    metrics->cost);

                if (metrics &&
                    (!best || metrics->cost < best_metrics.cost))
                {
                    best = std::move(*guided);
                    best_metrics = *metrics;
                    best_planner = guided_info.sampling_bridge_used ?
                        "guided_ptp+ompl/" + guided_info.bridge_planner : "guided_ptp";
                }
            }
        }
    if (!goodEnough() || compare_repaired_route) {
        unsigned direct_choices = 0;
        for (const auto& choice : fallback) {
            if(std::find(options.fallback_planners.begin(),options.fallback_planners.end(),choice.planner)==
                options.fallback_planners.end()) continue;
            tryPlanner(
                choice.pipeline,
                choice.planner,
                choice.time_s,
                choice.planning_attempts
            );

            ++direct_choices;
            // Useful guided waypoints are optional: also compare a direct route
            // from the original endpoints with BOTH bridge-capable planners.
            if (!options.compare_all_fallbacks && goodEnough() &&
                (!compare_repaired_route || direct_choices >= 2)) break;
        }
    }
    

    

    // One summary per transit planning call.
    if (best) {
        RCLCPP_INFO(
            logger,
            "[TRANSIT SELECT] planner=%s attempts=%d success=%d "
            "total=%.3f max_joint=%.3f max_step=%.3f "
            "cost=%.2f",
            best_planner.c_str(),
            attempts,
            successful,
            best_metrics.total,
            best_metrics.max_joint,
            best_metrics.max_step,
            best_metrics.cost);

        return best;
    }

    RCLCPP_WARN(
        logger,
        "[TRANSIT SELECT] no valid plan after %d attempts",
        attempts);

    return std::nullopt;
}
       

std::optional<MoveGroup::Plan> planTransit(
    MoveGroup& group, const rclcpp::Logger& logger,
    const moveit::core::RobotState& start_state, const moveit::core::RobotState& target_state,
    const TransitValidator& validate, bool compare_all_fallbacks)
{
    return planTransit(group, logger, start_state, target_state, validate, compare_all_fallbacks, {});
}

std::optional<MoveGroup::Plan> planTransit(
    MoveGroup& group, const rclcpp::Logger& logger,
    const moveit::core::RobotState& start_state, const moveit::core::RobotState& target_state,
    const TransitValidator& validate, bool compare_all_fallbacks,
    const std::function<moveit::core::MoveItErrorCode(MoveGroup&, MoveGroup::Plan&)>& request_plan,
    const planning_scene::PlanningSceneConstPtr& simplification_scene)
{
    using Plan = MoveGroup::Plan;

    struct Metrics {
        double total = 0.0;
        double max_joint = 0.0;
        double max_step = 0.0;
        double cost = std::numeric_limits<double>::infinity();
    };


    struct PlannerChoice {
        const char* pipeline;
        const char* planner;
        double time_s;
        int planning_attempts;
    };

    constexpr PlannerChoice fallback[] = {
        {"ompl", "RRTConnectkConfigDefault", 2.0, 1},
        {"ompl", "BiTRRTkConfigDefault",    3.0, 3},
        {"ompl", "APSConfigDefault",        5.0, 1},
        {"ompl", "LBKPIECEkConfigDefault",  3.0, 2},
        {"ompl", "LazyPRMkConfigDefault",   3.0, 2},
        {"ompl", "RRTstarkConfigDefault",   5.0, 2},
    };

    // Match CutGraphPlanner::transitCost().
    constexpr double preferred_travel = 1.0;
    constexpr double excess_weight = 8.0;

    // Quality triggers, not hard safety constraints.
    constexpr double good_cost = 75.0;
    constexpr double good_max_joint =3.5;


    const auto score = [&](const Plan& plan)
        -> std::optional<Metrics>
    {
        const auto& jt = plan.trajectory_.joint_trajectory;

        if (jt.points.empty() || jt.joint_names.empty())
            return std::nullopt;

        const auto& first = jt.points.front().positions;
        const auto& last = jt.points.back().positions;

        if (first.size() != jt.joint_names.size() ||
            last.size() != jt.joint_names.size())
            return std::nullopt;

        Metrics m;

        for (std::size_t j = 0; j < jt.joint_names.size(); ++j) {
            const auto& name = jt.joint_names[j];
            const auto& variables = start_state.getVariableNames();
            if (std::find(variables.begin(), variables.end(), name) == variables.end())
                return std::nullopt;

            // Reject a trajectory whose actual endpoints do not
            // match the requested joint configurations.
            const double endpoint_tol = 1e-3;

            const double q_start = start_state.getVariablePosition(name);
            const double q_goal  = target_state.getVariablePosition(name);

            if (!std::isfinite(first[j]) ||
                !std::isfinite(last[j]) ||
                !std::isfinite(q_start) ||
                !std::isfinite(q_goal) ||
                std::abs(first[j] - q_start) > endpoint_tol ||
                std::abs(last[j] - q_goal) > endpoint_tol)
            {
                return std::nullopt;
            }

            double travel = 0.0;

            for (std::size_t i = 1; i < jt.points.size(); ++i) {
                const auto& prev = jt.points[i - 1].positions;
                const auto& curr = jt.points[i].positions;

                if (prev.size() != jt.joint_names.size() ||
                    curr.size() != jt.joint_names.size())
                    return std::nullopt;

                const double delta =
                    std::abs(curr[j] - prev[j]);

                if (!std::isfinite(delta))
                    return std::nullopt;

                travel += delta;
                m.max_step = std::max(m.max_step, delta);
            }

            m.total += travel;
            m.max_joint = std::max(m.max_joint, travel);
        }

        const double excess =
            std::max(0.0, m.max_joint - preferred_travel);

        m.cost = m.total
            + 2.0 * m.max_joint
            + excess_weight * excess * excess;

        if (!std::isfinite(m.cost))
            return std::nullopt;

        return m;
    };

    std::optional<Plan> best;
    Metrics best_metrics;
    std::string best_planner;
    int successful = 0;
    int attempts = 0;

    const auto tryPlanner = [&](const std::string& pipeline,
                                const std::string& planner,
                                double planning_time,
                                unsigned int planning_attempts = 1
                            ) -> bool
    {

        ++attempts;

        group.clearPoseTargets();
        group.clearPathConstraints();

        group.setStartState(start_state);
        if (!group.setJointValueTarget(target_state))
            return false;

        group.setPlanningPipelineId(pipeline);
        group.setPlannerId(planner);
        group.setPlanningTime(planning_time);

        group.setMaxVelocityScalingFactor(0.05);
        group.setMaxAccelerationScalingFactor(0.01);
        group.setNumPlanningAttempts(planning_attempts);
        const auto t0 = std::chrono::steady_clock::now();

        Plan candidate;
        const auto result = request_plan ? request_plan(group, candidate) : group.plan(candidate);

        const double elapsed_s =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0).count();

        if (result != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_DEBUG(
                logger,
                "[TRANSIT TRY] %s/%s failed time=%.2fs",
                pipeline.c_str(), planner.c_str(), elapsed_s);
            return false;
        }

        if(pipeline=="ompl" && simplification_scene) {
            TransitPlannerOptions simplification;
            simplification.scene=simplification_scene;simplification.validate=validate;
            simplification.velocity_scaling=.05;simplification.acceleration_scaling=.01;
            simplification.guided_check_step_rad=.01;
            candidate=simplifyOmplTransit(candidate,group.getName(),simplification,logger);
        }
        auto metrics = score(candidate);

        if (!metrics || (validate && !validate(candidate))) {
            RCLCPP_DEBUG(
                logger,
                "[TRANSIT TRY] %s/%s rejected by trajectory checks time=%.2fs",
                pipeline.c_str(), planner.c_str(), elapsed_s);
            return false;
        }

        RCLCPP_DEBUG(
            logger,
            "[TRANSIT TRY] %s/%s cost=%.2f max_joint=%.3f time=%.2fs",
            pipeline.c_str(), planner.c_str(),
            metrics->cost, metrics->max_joint, elapsed_s);

        ++successful;

        if (!best || metrics->cost < best_metrics.cost) {
            best = std::move(candidate);
            best_metrics = *metrics;
            best_planner = pipeline + "/" + planner;
        }

        return true;
    };

    const auto goodEnough = [&]() {
        return best &&
            best_metrics.cost <= good_cost &&
            best_metrics.max_joint <= good_max_joint;
    };

    // 1. Fast, deterministic joint-space motion.
    tryPlanner("pilz_industrial_motion_planner", "PTP", 2.0);
    // if (!goodEnough()) {
    //     //2. try chomp and if its goode enough return it 
    //     tryPlanner("chomp","CHOMP",2.0);
    // }
    // Successful, good-quality PTP: stop immediately.
    if (!goodEnough()) {

        for (const auto& choice : fallback) {
            tryPlanner(
                choice.pipeline,
                choice.planner,
                choice.time_s,
                choice.planning_attempts
            );

            if (!compare_all_fallbacks && goodEnough())
                break;
        }
    }

    // One summary per transit planning call.
    if (best) {
        RCLCPP_INFO(
            logger,
            "[TRANSIT SELECT] planner=%s attempts=%d success=%d "
            "total=%.3f max_joint=%.3f max_step=%.3f "
            "cost=%.2f",
            best_planner.c_str(),
            attempts,
            successful,
            best_metrics.total,
            best_metrics.max_joint,
            best_metrics.max_step,
            best_metrics.cost);

        return best;
    }

    RCLCPP_WARN(
        logger,
        "[TRANSIT SELECT] no valid plan after %d attempts",
        attempts);

    return std::nullopt;
}
}
