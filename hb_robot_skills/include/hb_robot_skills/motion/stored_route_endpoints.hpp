#pragma once

#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace hb_robot_skills::motion {
// Match the per-joint continuity tolerance used when splicing stored station
// routes. A sum over six joints is not an endpoint tolerance for one joint.
inline constexpr double stored_route_endpoint_tolerance_rad = 1e-4;

inline bool checkStoredRouteEndpoints(const moveit_msgs::msg::RobotTrajectory& route,
    const std::vector<std::string>& names, const std::vector<double>& start,
    const std::vector<double>& end, std::string& detail) {
  const auto& t=route.joint_trajectory;
  const auto reject=[&](const std::string& why) { detail="predicate="+why;return false; };
  if(names.empty() || names.size()!=start.size() || names.size()!=end.size() ||
      t.joint_names.size()!=names.size() || t.points.empty() ||
      t.points.front().positions.size()!=names.size() || t.points.back().positions.size()!=names.size() ||
      !route.multi_dof_joint_trajectory.points.empty()) return reject("route_endpoint_layout");
  double start_max=0,end_max=0,start_sum=0,end_sum=0;
  std::string start_joint=names.front(),end_joint=names.front();
  double start_actual=0,start_expected=0,end_actual=0,end_expected=0;
  for(size_t i=0;i<names.size();++i) {
    if(std::count(names.begin(),names.end(),names[i])!=1 ||
       std::count(t.joint_names.begin(),t.joint_names.end(),names[i])!=1)
      return reject("route_endpoint_joint:"+names[i]);
    const auto j=std::find(t.joint_names.begin(),t.joint_names.end(),names[i])-t.joint_names.begin();
    const double a=t.points.front().positions[j],b=t.points.back().positions[j];
    if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(start[i])||!std::isfinite(end[i]))
      return reject("route_endpoint_nonfinite:"+names[i]);
    // Never wrap joint coordinates: equivalent orientations can be a different
    // commanded branch, with a completely different path between them.
    const double da=std::abs(a-start[i]),db=std::abs(b-end[i]);
    start_sum+=da;end_sum+=db;
    if(i==0||da>start_max) {start_max=da;start_joint=names[i];start_actual=a;start_expected=start[i];}
    if(i==0||db>end_max) {end_max=db;end_joint=names[i];end_actual=b;end_expected=end[i];}
  }
  const bool valid=start_max<=stored_route_endpoint_tolerance_rad && end_max<=stored_route_endpoint_tolerance_rad;
  std::ostringstream out;out<<std::setprecision(10)
      <<"predicate="<<(valid?"endpoints_match":"route_endpoint_mismatch")
      <<" tolerance_per_joint_rad="<<stored_route_endpoint_tolerance_rad
      <<" start_max_rad="<<start_max<<" start_joint="<<start_joint
      <<" start_actual_rad="<<start_actual<<" start_expected_rad="<<start_expected
      <<" end_max_rad="<<end_max<<" end_joint="<<end_joint
      <<" end_actual_rad="<<end_actual<<" end_expected_rad="<<end_expected
      <<" start_sum_rad="<<start_sum<<" end_sum_rad="<<end_sum;
  detail=out.str();return valid;
}

inline bool checkStoredRouteEndpoints(const moveit_msgs::msg::RobotTrajectory& route,
    const moveit::core::RobotState& start,const moveit::core::RobotState& end,
    const std::string& group,std::string& detail) {
  const auto* jmg=start.getJointModelGroup(group);
  if(!jmg || !end.getJointModelGroup(group)) {detail="predicate=route_endpoint_group_missing";return false;}
  std::vector<double> a,b;start.copyJointGroupPositions(jmg,a);end.copyJointGroupPositions(group,b);
  return checkStoredRouteEndpoints(route,jmg->getVariableNames(),a,b,detail);
}
} // namespace hb_robot_skills::motion
