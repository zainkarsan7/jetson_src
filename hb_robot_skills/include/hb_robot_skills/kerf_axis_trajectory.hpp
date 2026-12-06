#pragma once
#include "hb_robot_skills/kerf_projection.hpp"
#include <hb_robot_interfaces/msg/cut_axis_trajectory.hpp>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <set>

namespace hb_robot_skills {
// Diagnostic FK of the exact stored executable. No current-state queries, IK,
// TF lookups, or geometry inferred from the nominal feature orientation.
inline KerfAxisPath kerfAxisTrajectory(const hb_robot_interfaces::msg::CutAxisTrajectory& record,
    const moveit::core::RobotModelConstPtr& model,const std::string& group) {
  const auto& torch_link=record.tcp_link;
  const auto& jt=record.trajectory.joint_trajectory;
  if(!model || !model->hasLinkModel(torch_link) || !model->getJointModelGroup(group) ||
      record.header.frame_id!=model->getModelFrame() || record.plan_id.empty() ||
      record.feature_id.empty() || jt.points.size()<2 || jt.points.size()>20000)
    throw std::invalid_argument("Invalid axis trajectory identity/frame/range");
  std::set<std::string> names(jt.joint_names.begin(),jt.joint_names.end());
  if(names.size()!=jt.joint_names.size()) throw std::invalid_argument("Duplicate axis trajectory joints");
  const auto& variables=model->getVariableNames();
  for(const auto& name:names)
    if(std::find(variables.begin(),variables.end(),name)==variables.end())
      throw std::invalid_argument("Unknown axis trajectory joint");
  for(const auto& name:model->getJointModelGroup(group)->getVariableNames())
    if(!names.count(name)) throw std::invalid_argument("Incomplete axis trajectory joints");
  KerfAxisPath out;out.plan=record.plan_id;out.feature=record.feature_id;
  moveit::core::RobotState state(model);state.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(record.start_state,state);
  const size_t first=0,last=jt.points.size()-1;
  // Bounded display polyline; both endpoints always included.
  const size_t steps=std::min<size_t>(255,last-first);
  for(size_t k=0;k<=steps;++k) {
    const auto& point=jt.points[first+k*(last-first)/steps];
    if(point.positions.size()!=jt.joint_names.size()) throw std::invalid_argument("Malformed axis trajectory waypoint");
    for(size_t j=0;j<jt.joint_names.size();++j) {
      if(!std::isfinite(point.positions[j])) throw std::invalid_argument("Nonfinite axis trajectory joint");
      state.setVariablePosition(jt.joint_names[j],point.positions[j]);
    }
    state.update();out.tcp_poses.push_back(state.getGlobalLinkTransform(torch_link));
  }
  return out;
}
} // namespace hb_robot_skills
