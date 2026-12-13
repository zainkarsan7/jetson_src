#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include "hb_robot_skills/motion/workpiece_transit_scene.hpp"

namespace hb_robot_skills::motion {

// A CurrentStateMonitor copy can have current joint positions but stale cached
// collision transforms. Refresh the copy before using MoveIt's const overload.
// Preserve all non-arm joints/attached bodies from that state.
inline bool checkedStationaryState(moveit::core::RobotState& state,
    const planning_scene::PlanningSceneConstPtr& scene, const std::string& group,
    std::string& failure) {
  failure.clear();
  if (!scene) { failure="scene_missing"; return false; }
  const auto* jmg=state.getJointModelGroup(group);
  if (!jmg) { failure="group_missing"; return false; }
  state.update();
  if (!state.satisfiesBounds(jmg)) { failure="joint_bounds"; return false; }
  collision_detection::CollisionRequest request;
  request.group_name=group; request.contacts=true; request.max_contacts=10;
  collision_detection::CollisionResult result;
  scene->checkCollision(request,result,state);
  if (!result.collision) {
    failure=stateFeasibilityFailure(scene,state);
    return failure.empty();
  }
  std::ostringstream detail; detail<<"collision";
  for (const auto& entry:result.contacts) {
    detail<<" pair="<<entry.first.first<<"/"<<entry.first.second;
    if (!entry.second.empty()) detail<<" depth_mm="<<1000*entry.second.front().depth;
  }
  failure=detail.str(); return false;
}

// Validate candidate paths before portfolio selection, and again against the
// refreshed scene before execution. Use the scene's non-arm joints/attachments.
inline bool checkedJointPath(const moveit_msgs::msg::RobotTrajectory& trajectory,
    const planning_scene::PlanningSceneConstPtr& scene, const std::string& group,
    std::string& failure, double step_rad = 0.01) {
  failure.clear();
  const auto reject = [&](const std::string& reason) { failure=reason; return false; };
  if (!scene) return reject("scene_missing");
  if (!std::isfinite(step_rad) || step_rad<=0) return reject("invalid_check_step");
  if (!trajectory.multi_dof_joint_trajectory.points.empty()) return reject("unsupported_multidof_path");
  const auto& jt=trajectory.joint_trajectory;
  auto state=scene->getCurrentState();
  const auto* jmg=state.getJointModelGroup(group);
  if (!jmg || jt.points.empty() || jt.joint_names.size()!=jmg->getVariableCount())
    return reject("joint_layout_or_empty_path");
  for (const auto& name:jmg->getVariableNames())
    if (std::count(jt.joint_names.begin(),jt.joint_names.end(),name)!=1)
      return reject("joint_layout:"+name);
  for (const auto& point:jt.points) {
    if (point.positions.size()!=jt.joint_names.size()) return reject("point_layout");
    for (const double q:point.positions) if (!std::isfinite(q)) return reject("nonfinite_position");
  }
  const auto check = [&](const std::vector<double>& q, std::size_t segment, double fraction) {
    state.setVariablePositions(jt.joint_names,q); state.update();
    std::ostringstream where; where<<" segment="<<segment<<" fraction="<<fraction;
    if (!state.satisfiesBounds(jmg)) return reject("joint_bounds"+where.str());
    collision_detection::CollisionRequest request;
    request.group_name=group; request.contacts=true; request.max_contacts=1;
    collision_detection::CollisionResult result;
    scene->checkCollision(request,result,state);
    if (!result.collision) {
      const auto feasible=stateFeasibilityFailure(scene,state);
      return feasible.empty() || reject(feasible+where.str());
    }
    if (!result.contacts.empty()) where<<" pair="<<result.contacts.begin()->first.first
        <<"/"<<result.contacts.begin()->first.second;
    return reject("collision"+where.str());
  };
  if (!check(jt.points.front().positions,0,0)) return false;
  for (std::size_t i=1;i<jt.points.size();++i) {
    const auto& a=jt.points[i-1].positions; const auto& b=jt.points[i].positions;
    double delta=0;
    for (std::size_t j=0;j<a.size();++j) delta=std::max(delta,std::abs(b[j]-a[j]));
    const auto steps=std::max(1.0,std::ceil(delta/step_rad));
    // Also prevents unbounded work on a corrupt trajectory.
    if (!std::isfinite(steps) || steps>1000000) return reject("invalid_segment_extent");
    std::vector<double> q(a.size());
    for (std::size_t k=1;k<=static_cast<std::size_t>(steps);++k) {
      const double fraction=static_cast<double>(k)/steps;
      for (std::size_t j=0;j<a.size();++j) q[j]=a[j]+fraction*(b[j]-a[j]);
      if (!check(q,i-1,fraction)) return false;
    }
  }
  return true;
}
} // namespace hb_robot_skills::motion
