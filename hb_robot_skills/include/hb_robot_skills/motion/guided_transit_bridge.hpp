#pragma once

#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/stationary_state.hpp"
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>

namespace hb_robot_skills::motion {

struct GuidedBridgePlanner {
  const char* id;
  double time_s;
  unsigned attempts;
};

struct GuidedSampleFactors { double alpha, lift, lateral; };

inline GuidedSampleFactors guidedSampleFactors(unsigned index, bool interleave_lateral) {
  constexpr std::array<double,3> alphas{{0.5,0.3,0.7}};
  constexpr std::array<double,3> lifts{{1.0,1.5,2.0}};
  constexpr std::array<double,3> laterals{{0.0,1.0,-1.0}};
  // Put both lateral signs within the first three positions. Previously a
  // 50-call IK budget expired before position ten, the first lateral sample.
  if (interleave_lateral)
    return {alphas[(index/3)%3],lifts[(index/9)%3],laterals[index%3]};
  return {alphas[index%3],lifts[(index/3)%3],laterals[(index/9)%3]};
}

// The same travel objective used by planTransit, evaluated on the WHOLE route,
// including retained legs. A short bridge can still make a long overall detour.
inline double guidedRouteCost(const MoveGroup::Plan& plan) {
  const auto& t = plan.trajectory_.joint_trajectory;
  if (t.joint_names.empty() || t.points.size() < 2)
    return std::numeric_limits<double>::infinity();
  std::vector<double> travel(t.joint_names.size(), 0.0);
  for (std::size_t i = 0; i < t.points.size(); ++i) {
    if (t.points[i].positions.size() != travel.size())
      return std::numeric_limits<double>::infinity();
    for (std::size_t j = 0; j < travel.size(); ++j) {
      if (!std::isfinite(t.points[i].positions[j]))
        return std::numeric_limits<double>::infinity();
      if (i) travel[j] += std::abs(t.points[i].positions[j] - t.points[i-1].positions[j]);
    }
  }
  double total = 0.0, maximum = 0.0;
  for (double d : travel) { total += d; maximum = std::max(maximum, d); }
  const double excess = std::max(0.0, maximum - 1.0);
  return total + 2.0 * maximum + 8.0 * excess * excess;
}

// Rebuild timing without changing any commanded joint coordinates. Validate
// every shared endpoint before dropping its duplicate, then validate the whole
// assembled path against the caller's unchanged scene and application rules.
inline std::optional<MoveGroup::Plan> assembleGuidedTransit(
    const moveit::core::RobotState& start, const moveit::core::RobotState& target,
    const std::string& group, const std::vector<MoveGroup::Plan>& segments,
    double velocity, double acceleration, const TransitValidator& validate,
    std::string& error) {
  const auto* jmg = start.getJointModelGroup(group);
  if (!jmg || segments.empty()) { error = "empty_route_or_group"; return {}; }
  const auto matches = [&](const auto& a, const auto& b) {
    for (const auto& name : jmg->getVariableNames()) {
      const double x = a.getVariablePosition(name), y = b.getVariablePosition(name);
      if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x-y) > 1e-3) return false;
    }
    return true;
  };
  robot_trajectory::RobotTrajectory combined(start.getRobotModel(), group);
  auto previous = stationaryState(start);
  for (const auto& segment : segments) {
    const auto& t = segment.trajectory_.joint_trajectory;
    if (!segment.trajectory_.multi_dof_joint_trajectory.points.empty() || t.points.size() < 2 ||
        t.joint_names.size() != jmg->getVariableCount()) {
      error = "malformed_segment"; return {};
    }
    for (const auto& name : jmg->getVariableNames()) {
      if (std::count(t.joint_names.begin(), t.joint_names.end(), name) != 1) {
        error = "missing_or_duplicate_joint"; return {};
      }
    }
    for (const auto& p : t.points) {
      if (p.positions.size() != t.joint_names.size() ||
          !std::all_of(p.positions.begin(), p.positions.end(), [](double q) { return std::isfinite(q); })) {
        error = "malformed_joint_positions"; return {};
      }
    }
    robot_trajectory::RobotTrajectory part(start.getRobotModel(), group);
    part.setRobotTrajectoryMsg(previous, segment.trajectory_);
    if (!matches(previous, part.getFirstWayPoint())) { error = "segment_boundary_mismatch"; return {}; }
    for (std::size_t i = 0; i < part.getWayPointCount(); ++i) {
      if (!part.getWayPoint(i).satisfiesBounds(jmg)) { error = "joint_bounds"; return {}; }
      // Recompute derivatives for the entire stopped route; retained leg
      // velocities (or a timed sweep seed) are not boundary conditions here.
      if (combined.empty() || i) combined.addSuffixWayPoint(stationaryState(part.getWayPoint(i)), 0.0);
    }
    previous = part.getLastWayPoint();
  }
  if (combined.getWayPointCount() < 2 || !matches(previous, target)) {
    error = "route_endpoint_mismatch"; return {};
  }
  trajectory_processing::IterativeParabolicTimeParameterization timing;
  if (!timing.computeTimeStamps(combined, velocity, acceleration)) {
    error = "time_parameterization"; return {};
  }
  MoveGroup::Plan result;
  moveit::core::robotStateToRobotStateMsg(stationaryState(start), result.start_state_);
  combined.getRobotTrajectoryMsg(result.trajectory_);
  if (validate && !validate(result)) { error = "assembled_route_validation"; return {}; }
  error.clear();
  return result;
}

// Request only the unresolved frontier-to-frontier connection. Assembly keeps
// all successful front/back legs in travel order. Exceptions (including cancel)
// propagate; a failed/invalid first bridge does not hide the second alternative.
// A comparison deadline can end the search, but cannot erase a validated route.
template<class Request, class Assemble>
std::optional<MoveGroup::Plan> selectGuidedSamplingBridge(
    std::size_t retained_legs, Request request, Assemble assemble,
    std::string& selected_planner, double rrtconnect_time_s = 2.0,
    double bitrrt_time_s = 3.0) {
  selected_planner.clear();
  if (!retained_legs) return {}; // The outer portfolio already tries direct OMPL.
  const std::array<GuidedBridgePlanner, 2> planners{{
      {"RRTConnectkConfigDefault", rrtconnect_time_s, 1},
      {"BiTRRTkConfigDefault", bitrrt_time_s, 3}}};
  std::optional<MoveGroup::Plan> best;
  double best_cost = std::numeric_limits<double>::infinity();
  for (const auto& choice : planners) {
    std::optional<MoveGroup::Plan> bridge;
    try {
      bridge = request(choice);
    } catch (const PlanningInterrupted& interrupted) {
      if (interrupted.reason != PlanningInterrupted::Reason::Deadline) throw;
      break;
    }
    if (!bridge) continue;
    auto whole = assemble(*bridge);
    if (!whole) continue;
    const double cost = guidedRouteCost(*whole);
    if (std::isfinite(cost) && cost < best_cost) {
      best = std::move(whole); best_cost = cost; selected_planner = choice.id;
    }
  }
  return best;
}
} // namespace hb_robot_skills::motion
