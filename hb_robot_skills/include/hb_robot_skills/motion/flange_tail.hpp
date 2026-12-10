#pragma once
#include "hb_robot_skills/motion/flange_lead_in.hpp"

namespace hb_robot_skills::motion {
// Extend the retained endpoint in Cartesian space, never extrapolate joints.
// The caller collision-checks BOTH legs in the current cut scene before approval.
using TailIK = std::function<bool(moveit::core::RobotState&,const Eigen::Isometry3d&)>;
inline bool addFlangeTail(ExecutableCut& cut, hb_perception::ProfileCutFeatureType type,
    bool ends_at_feature_boundary, const moveit::core::RobotModelConstPtr& model,
    const std::string& group,const std::string& tcp,double velocity,double acceleration,
    const TailIK& solve) {
  if(type!=hb_perception::ProfileCutFeatureType::Flange || !ends_at_feature_boundary ||
      cut.parameters.flange_lead_out_m<=0 || cut.flange_tail) return false;
  const double distance=cut.parameters.flange_lead_out_m;
  if(!std::isfinite(distance) || distance>.02) throw std::runtime_error("flange_tail_invalid_distance");
  const auto& original=cut.canonical_process?cut.canonical_process->cut:cut.process.cut;
  const auto& jt=original.trajectory_.joint_trajectory;
  if(jt.points.size()<2) throw std::runtime_error("flange_tail_missing_canonical_path");
  moveit::core::RobotState state(model);state.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(original.start_state_,state);
  state.setVariablePositions(jt.joint_names,jt.points.front().positions);state.update();
  const Eigen::Vector3d first=state.getGlobalLinkTransform(tcp).translation();
  state.setVariablePositions(jt.joint_names,jt.points.back().positions);state.update();
  const Eigen::Isometry3d endpoint=state.getGlobalLinkTransform(tcp);
  const Eigen::Vector3d delta=endpoint.translation()-first;
  if(delta.norm()<1e-6) throw std::runtime_error("flange_tail_zero_length");
  ResidualPlan out;out.trajectory_.joint_trajectory.joint_names=jt.joint_names;
  moveit::core::robotStateToRobotStateMsg(state,out.start_state_);
  const auto append=[&](double time) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    for(const auto& name:jt.joint_names) p.positions.push_back(state.getVariablePosition(name));
    p.time_from_start=rclcpp::Duration::from_seconds(time);
    out.trajectory_.joint_trajectory.points.push_back(p);
  };
  append(0);const size_t steps=std::max<size_t>(1,std::ceil(distance/.001));
  for(size_t i=1;i<=steps;++i) {
    const auto previous=state;auto target=endpoint;
    target.translation()+=delta.normalized()*(distance*i/steps);
    if(!solve(state,target)) throw std::runtime_error("flange_tail_ik_no_solution");
    state.update();
    if(!state.satisfiesBounds(model->getJointModelGroup(group))) throw std::runtime_error("flange_tail_joint_bounds");
    for(const auto& name:jt.joint_names)
      if(!std::isfinite(state.getVariablePosition(name)) ||
          std::abs(state.getVariablePosition(name)-previous.getVariablePosition(name))>.15)
        throw std::runtime_error("flange_tail_joint_branch");
    const auto actual=state.getGlobalLinkTransform(tcp);
    if((actual.translation()-target.translation()).norm()>.0005 ||
        Eigen::AngleAxisd(target.linear().transpose()*actual.linear()).angle()>.005)
      throw std::runtime_error("flange_tail_cartesian_error");
    append(distance*i/steps/cut.parameters.cut_speed_m_s);
  }
  out=retimeResidualTrajectory(out,model,group,tcp,cut.parameters.cut_speed_m_s,velocity,acceleration);
  auto back=out;back.trajectory_=reverseStoppedTrajectory(out.trajectory_);
  back=retimeResidualTrajectory(back,model,group,tcp,cut.parameters.approach_vel_m_s,velocity,acceleration);
  cut.flange_tail=out;cut.flange_tail_return=back;return true;
}

// An interrupted tail can end anywhere on its checked continuation. Use only
// the reverse suffix, preserving the exact saved retract-start joint state.
inline ResidualPlan flangeTailReturnConnection(const ExecutableCut& cut,
    moveit::core::RobotState actual,const moveit::core::RobotModelConstPtr& model,
    const std::string& group,const std::string& tcp,double velocity,double acceleration) {
  if(!cut.flange_tail || !cut.flange_tail_return) throw std::runtime_error("flange_tail_not_prepared");
  const auto& tail=*cut.flange_tail;const auto& jt=tail.trajectory_.joint_trajectory;
  auto state=actual;std::vector<Eigen::Vector3d> xyz;
  for(const auto& p:jt.points) {
    state.setVariablePositions(jt.joint_names,p.positions);state.update();xyz.push_back(state.getGlobalLinkTransform(tcp).translation());
  }
  actual.update();const Eigen::Vector3d delta=xyz.back()-xyz.front();const double length=delta.norm();
  const Eigen::Vector3d offset=actual.getGlobalLinkTransform(tcp).translation()-xyz.front();
  const double distance=offset.dot(delta)/length;
  if(!std::isfinite(distance) || distance<-.002 || distance>length+.002 ||
      (offset-distance*delta/length).norm()>.005) throw std::runtime_error("flange_tail_actual_off_path");
  ResidualPlan back;
  if(distance>1e-7) {
    std::vector<double> progress;for(const auto& p:xyz) progress.push_back((p-xyz.front()).dot(delta)/(length*length));
    back=splitResidualTrajectory(tail,progress,0,std::clamp(distance/length,1e-6,1.0))[1];
    back.trajectory_=reverseStoppedTrajectory(back.trajectory_);
  } else {
    back=tail;back.trajectory_.joint_trajectory.points={jt.points.front()};
  }
  auto& points=back.trajectory_.joint_trajectory.points;auto first=points.front();first.positions.clear();
  for(const auto& name:jt.joint_names) first.positions.push_back(actual.getVariablePosition(name));
  for(size_t j=0;j<first.positions.size();++j)
    if(std::abs(first.positions[j]-points.front().positions[j])>.02) throw std::runtime_error("flange_tail_return_joint_branch");
  for(auto& p:points) p.time_from_start=rclcpp::Duration(p.time_from_start)+rclcpp::Duration::from_seconds(.1);
  first.time_from_start=rclcpp::Duration::from_seconds(0);points.insert(points.begin(),first);
  moveit::core::robotStateToRobotStateMsg(actual,back.start_state_);
  return retimeResidualTrajectory(back,model,group,tcp,cut.parameters.approach_vel_m_s,velocity,acceleration);
}
} // namespace hb_robot_skills::motion
