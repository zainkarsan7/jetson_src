#pragma once
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/duration.hpp>
#include <array>
#include <cmath>
#include <stdexcept>

namespace hb_robot_skills::motion {
inline moveit_msgs::msg::RobotTrajectory spliceStoppedTrajectories(
    const moveit_msgs::msg::RobotTrajectory& a,const moveit_msgs::msg::RobotTrajectory& b) {
  auto out=a;auto& dst=out.joint_trajectory;const auto& src=b.joint_trajectory;
  if(!a.multi_dof_joint_trajectory.points.empty() || !b.multi_dof_joint_trajectory.points.empty() ||
      dst.joint_names!=src.joint_names || dst.points.empty() || src.points.empty() ||
      dst.points.back().positions.size()!=dst.joint_names.size() ||
      src.points.front().positions.size()!=dst.joint_names.size())
    throw std::runtime_error("Station route splice has incompatible joint layout");
  for(size_t i=0;i<dst.joint_names.size();++i)
    if(!std::isfinite(dst.points.back().positions[i]) || !std::isfinite(src.points.front().positions[i]) ||
        std::abs(dst.points.back().positions[i]-src.points.front().positions[i])>1e-4)
      throw std::runtime_error("Station route splice has discontinuous joints");
  for(const auto* point:std::array<const trajectory_msgs::msg::JointTrajectoryPoint*,2>{&dst.points.back(),&src.points.front()})
    for(double velocity:point->velocities) if(!std::isfinite(velocity) || std::abs(velocity)>1e-4)
      throw std::runtime_error("Station route splice requires a stopped boundary");
  const auto offset=rclcpp::Duration(dst.points.back().time_from_start);
  const auto origin=rclcpp::Duration(src.points.front().time_from_start);
  for(size_t i=1;i<src.points.size();++i) {
    auto point=src.points[i];
    point.time_from_start=offset+rclcpp::Duration(point.time_from_start)-origin;
    if(rclcpp::Duration(point.time_from_start)<=rclcpp::Duration(dst.points.back().time_from_start))
      throw std::runtime_error("Station route splice has non-increasing timestamps");
    dst.points.push_back(std::move(point));
  }
  return out;
}
} // namespace hb_robot_skills::motion
