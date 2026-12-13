#pragma once
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/duration.hpp>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace hb_robot_skills::motion {
// Per-joint accumulated travel beyond the direct, UNWRAPPED endpoint change.
// A cost penalty alone must not admit multi-turn detours when all other plans fail.
inline double maximumExcessJointTravel(const moveit_msgs::msg::RobotTrajectory& path) {
  const auto& t=path.joint_trajectory;
  const auto invalid=std::numeric_limits<double>::infinity();
  if(t.joint_names.empty() || t.points.empty()) return invalid;
  for(const auto& p:t.points) {
    if(p.positions.size()!=t.joint_names.size()) return invalid;
    for(const auto q:p.positions) if(!std::isfinite(q)) return invalid;
  }
  double maximum=0;
  for(size_t j=0;j<t.joint_names.size();++j) {
    double travel=0;
    for(size_t i=1;i<t.points.size();++i)
      travel+=std::abs(t.points[i].positions[j]-t.points[i-1].positions[j]);
    maximum=std::max(maximum,travel-std::abs(t.points.back().positions[j]-t.points.front().positions[j]));
  }
  return maximum;
}

// Reverse a stopped joint route without asking a sampling planner to rediscover
// it. Callers must recheck the actual start and the current collision scene.
inline moveit_msgs::msg::RobotTrajectory reverseStoppedTrajectory(
    const moveit_msgs::msg::RobotTrajectory& input) {
  const auto& src=input.joint_trajectory;
  if(src.joint_names.empty() || src.points.empty() || !input.multi_dof_joint_trajectory.points.empty())
    throw std::runtime_error("Cannot reverse an empty or multi-DOF station route");
  int64_t previous=-1;
  for(const auto& p:src.points) {
    const auto time=rclcpp::Duration(p.time_from_start).nanoseconds();
    if(p.positions.size()!=src.joint_names.size() || time<0 || time<=previous ||
        (!p.velocities.empty() && p.velocities.size()!=src.joint_names.size()) ||
        (!p.accelerations.empty() && p.accelerations.size()!=src.joint_names.size()))
      throw std::runtime_error("Cannot reverse a malformed station route");
    for(const auto* values:{&p.positions,&p.velocities,&p.accelerations})
      for(const double value:*values) if(!std::isfinite(value))
        throw std::runtime_error("Cannot reverse nonfinite station route data");
    previous=time;
  }
  for(const auto* p:{&src.points.front(),&src.points.back()})
    for(const double velocity:p->velocities) if(std::abs(velocity)>1e-4)
      throw std::runtime_error("Station route reversal requires stopped endpoints");
  auto out=input;
  out.joint_trajectory.header.stamp=builtin_interfaces::msg::Time{};
  out.joint_trajectory.points.clear();
  const auto end=rclcpp::Duration(src.points.back().time_from_start);
  for(auto i=src.points.rbegin();i!=src.points.rend();++i) {
    auto p=*i;p.time_from_start=end-rclcpp::Duration(p.time_from_start);
    for(auto& velocity:p.velocities) velocity=-velocity;
    p.effort.clear(); // Feed-forward efforts cannot be inferred by time reversal.
    out.joint_trajectory.points.push_back(std::move(p));
  }
  return out;
}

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
      throw std::runtime_error("Station route splice has discontinuous joints: joint="+dst.joint_names[i]+
          " from="+std::to_string(dst.points.back().positions[i])+" to="+std::to_string(src.points.front().positions[i])+
          " delta_rad="+std::to_string(std::abs(dst.points.back().positions[i]-src.points.front().positions[i]))+" limit_rad=0.0001");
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
