#pragma once
#include "hb_robot_skills/motion/cut_planner.hpp"
#include "hb_robot_skills/motion/residual_trajectory.hpp"

namespace hb_robot_skills::motion {
// No new IK branch: reuse the validated LIN's joint samples, split at measured
// TCP progress and retime stopped boundaries. Rotation/clearance stay on path.
inline bool addFlangeLeadIn(ExecutableCut& cut, hb_perception::ProfileCutFeatureType type,
    const moveit::core::RobotModelConstPtr& model, const std::string& group,
    const std::string& tcp, double velocity, double acceleration) {
  if(type!=hb_perception::ProfileCutFeatureType::Flange || cut.canonical_process ||
      cut.parameters.flange_lead_in_m<=0) return false;
  const auto& original=cut.process.cut;
  const auto& jt=original.trajectory_.joint_trajectory;
  if(jt.points.size()<2) throw std::runtime_error("flange_lead_in_empty_cut");
  moveit::core::RobotState state(model);state.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(original.start_state_,state);
  std::vector<Eigen::Vector3d> points;
  for(const auto& p:jt.points) {
    state.setVariablePositions(jt.joint_names,p.positions);state.update();
    points.push_back(state.getGlobalLinkTransform(tcp).translation());
  }
  const Eigen::Vector3d direction=points.back()-points.front();
  const double length=direction.norm();
  if(!(length>1e-6)) throw std::runtime_error("flange_lead_in_zero_length");
  std::vector<double> progress;
  for(const auto& p:points) progress.push_back((p-points.front()).dot(direction)/(length*length));
  const double requested=cut.parameters.flange_lead_in_m;
  // Tiny residuals must not move the ignition point outside their interval.
  const double offset=std::min(requested,0.5*length);
  auto pieces=splitResidualTrajectory(original,progress,0.0,offset/length);
  auto prefix=retimeResidualTrajectory(pieces[1],model,group,tcp,
      cut.parameters.approach_vel_m_s,velocity,acceleration);
  // A configurable shorter back-cut is permitted, but never extrapolate past
  // the planned feature edge. Zero/disabled means forward-only from entry.
  const double back=cut.parameters.flange_back_cut_enabled ?
      std::min(offset,cut.parameters.flange_back_cut_m):0.0;
  auto forward_parts=splitResidualTrajectory(original,progress,(offset-back)/length,1.0);
  auto full=retimeResidualTrajectory(forward_parts[1],model,group,tcp,
      cut.parameters.cut_speed_m_s,velocity,acceleration);
  const auto approach=joinResidualPlans(cut.process.approach,prefix);
  auto execution=full;
  if(back>1e-6) {
    auto back_parts=splitResidualTrajectory(original,progress,(offset-back)/length,offset/length);
    auto backtrack=retimeResidualTrajectory(back_parts[1],model,group,tcp,
        cut.parameters.cut_speed_m_s,velocity,acceleration);
    backtrack.trajectory_=reverseStoppedTrajectory(backtrack.trajectory_);
    state.setVariablePositions(jt.joint_names,backtrack.trajectory_.joint_trajectory.points.front().positions);
    state.update();moveit::core::robotStateToRobotStateMsg(state,backtrack.start_state_);
    execution=joinResidualPlans(backtrack,full);
    cut.flange_backtrack=backtrack;
    const double retry=offset+cut.parameters.flange_retry_extra_inboard_m;
    if(!cut.flange_retry_used && cut.parameters.flange_retry_extra_inboard_m>0 && retry<length-1e-6) {
      auto retry_parts=splitResidualTrajectory(original,progress,retry/length,1.0);
      cut.flange_reentry_forward=retimeResidualTrajectory(retry_parts[1],model,group,tcp,
          cut.parameters.cut_speed_m_s,velocity,acceleration);
      cut.applied_flange_reentry_m=retry;
    }
  }
  cut.flange_forward=full;
  cut.canonical_process=cut.process;
  cut.process.approach=approach;cut.process.cut=execution;
  cut.applied_flange_lead_in_m=offset;
  cut.applied_flange_back_cut_m=back;
  return true;
}

// Reconnect the stopped arm to the preapproved retry entry along the retained
// LIN. A small actual-to-path correction is checked again against collisions by
// the caller; never reinterpret a different arm branch as the same TCP path.
inline ResidualPlan flangeReentryConnection(const ExecutableCut& cut,
    moveit::core::RobotState actual,const moveit::core::RobotModelConstPtr& model,
    const std::string& group,const std::string& tcp,double velocity,double acceleration) {
  if(!cut.canonical_process || !cut.flange_reentry_forward)
    throw std::runtime_error("flange_reentry_not_prepared");
  const auto& original=cut.canonical_process->cut;
  const auto& jt=original.trajectory_.joint_trajectory;
  actual.update();auto state=actual;std::vector<Eigen::Vector3d> xyz;
  for(const auto& p:jt.points) {
    state.setVariablePositions(jt.joint_names,p.positions);state.update();
    xyz.push_back(state.getGlobalLinkTransform(tcp).translation());
  }
  const Eigen::Vector3d direction=xyz.back()-xyz.front();const double length=direction.norm();
  const Eigen::Vector3d delta=actual.getGlobalLinkTransform(tcp).translation()-xyz.front();
  const double distance=delta.dot(direction)/length;
  const double cross=(delta-distance*direction/length).norm();
  if(!std::isfinite(distance) || cross>.005 || distance<-.002 ||
      distance>cut.applied_flange_lead_in_m+.002 || distance>=cut.applied_flange_reentry_m)
    throw std::runtime_error("flange_reentry_actual_outside_backcut");
  std::vector<double> progress;
  for(const auto& p:xyz) progress.push_back((p-xyz.front()).dot(direction)/(length*length));
  auto parts=splitResidualTrajectory(original,progress,std::max(0.0,distance/length),cut.applied_flange_reentry_m/length);
  auto connection=parts[1];auto& points=connection.trajectory_.joint_trajectory.points;
  auto first=points.front();first.positions.clear();
  for(const auto& joint:jt.joint_names) first.positions.push_back(actual.getVariablePosition(joint));
  for(size_t j=0;j<first.positions.size();++j)
    if(std::abs(first.positions[j]-points.front().positions[j])>.02)
      throw std::runtime_error("flange_reentry_joint_branch_mismatch");
  for(auto& p:points) p.time_from_start=rclcpp::Duration(p.time_from_start)+rclcpp::Duration::from_seconds(.1);
  first.time_from_start=rclcpp::Duration::from_seconds(0);
  points.insert(points.begin(),first);
  moveit::core::robotStateToRobotStateMsg(actual,connection.start_state_);
  return retimeResidualTrajectory(connection,model,group,tcp,cut.parameters.approach_vel_m_s,velocity,acceleration);
}
inline void restoreCanonicalCut(ExecutableCut& cut) {
  if(cut.canonical_process) {cut.process=*cut.canonical_process;cut.canonical_process.reset();}
  cut.applied_flange_lead_in_m=0;
  cut.applied_flange_back_cut_m=0;cut.applied_flange_reentry_m=0;
  cut.flange_tail.reset();cut.flange_tail_return.reset();
  cut.flange_backtrack.reset();cut.flange_forward.reset();cut.flange_reentry_forward.reset();
}
} // namespace hb_robot_skills::motion
