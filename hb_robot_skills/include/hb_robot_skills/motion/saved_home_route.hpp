#pragma once
#include "hb_robot_skills/motion/residual_trajectory.hpp"
#include <optional>
#include <limits>

namespace hb_robot_skills::motion {
// Find a suffix on an existing return path using UNWRAPPED joint coordinates.
// Retain all later waypoints. The measured->saved start edge must subsequently
// pass the same collision validation as the rest of the route.
inline std::optional<ResidualPlan> savedReturnSuffix(const ResidualPlan& saved,
    const moveit::core::RobotState& actual,const moveit::core::RobotState& home,
    const moveit::core::JointModelGroup* group,double tolerance=.02) {
  const auto& jt=saved.trajectory_.joint_trajectory;
  if(!group || jt.points.empty() || !saved.trajectory_.multi_dof_joint_trajectory.points.empty() ||
     jt.joint_names.size()!=group->getVariableNames().size()) return {};
  std::set<std::string> names(jt.joint_names.begin(),jt.joint_names.end());
  for(const auto& name:group->getVariableNames()) if(!names.count(name)) return {};
  double best=std::numeric_limits<double>::infinity();size_t first=0;
  int64_t previous=-1;
  for(size_t i=0;i<jt.points.size();++i) {
    const auto& p=jt.points[i];double distance=0;
    const auto time=rclcpp::Duration(p.time_from_start).nanoseconds();
    if(p.positions.size()!=jt.joint_names.size() || time<0 || time<=previous) return {};
    previous=time;
    for(size_t j=0;j<jt.joint_names.size();++j) {
      if(!std::isfinite(p.positions[j])) return {};
      distance=std::max(distance,std::abs(p.positions[j]-actual.getVariablePosition(jt.joint_names[j])));
    }
    if(distance<best) {best=distance;first=i;}
  }
  for(size_t j=0;j<jt.joint_names.size();++j)
    if(std::abs(jt.points.back().positions[j]-home.getVariablePosition(jt.joint_names[j]))>1e-4) return {};
  if(best>tolerance) return {};
  auto out=saved;auto& points=out.trajectory_.joint_trajectory.points;
  points.erase(points.begin(),points.begin()+first);
  const auto origin=rclcpp::Duration(points.front().time_from_start);
  for(auto& p:points) {
    p.time_from_start=rclcpp::Duration(p.time_from_start)-origin;
    p.velocities.clear();p.accelerations.clear();p.effort.clear();
  }
  if(best>1e-10) {
    // A small start discrepancy is measured, never silently overwritten. Give
    // it positive time before standard retiming and collision revalidation.
    for(auto& p:points) p.time_from_start=rclcpp::Duration(p.time_from_start)+rclcpp::Duration::from_seconds(.1);
    auto start=points.front();start.time_from_start=rclcpp::Duration::from_seconds(0);
    for(size_t j=0;j<jt.joint_names.size();++j) start.positions[j]=actual.getVariablePosition(jt.joint_names[j]);
    points.insert(points.begin(),start);
  }
  moveit::core::robotStateToRobotStateMsg(actual,out.start_state_);
  out.trajectory_.joint_trajectory.header.stamp=builtin_interfaces::msg::Time{};
  return out;
}
} // namespace hb_robot_skills::motion
