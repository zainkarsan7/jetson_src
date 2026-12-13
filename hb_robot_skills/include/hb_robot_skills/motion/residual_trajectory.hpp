#pragma once
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/stationary_state.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <set>

namespace hb_robot_skills::motion {
using ResidualPlan = moveit::planning_interface::MoveGroupInterface::Plan;

// Keep the original joint branch and every interior waypoint. Only interval
// boundaries are interpolated; s is geometric progress, never time/sample index.
inline std::array<ResidualPlan,3> splitResidualTrajectory(const ResidualPlan& parent,
    const std::vector<double>& progress,double s0,double s1) {
  const auto& jt=parent.trajectory_.joint_trajectory;
  if(jt.points.size()<2 || progress.size()!=jt.points.size() || jt.joint_names.empty() ||
      !parent.trajectory_.multi_dof_joint_trajectory.points.empty() ||
      !std::isfinite(s0) || !std::isfinite(s1) || s0<0 || s1>1 || s0>=s1)
    throw std::invalid_argument("residual_interval_or_path_layout");
  std::set<std::string> names(jt.joint_names.begin(),jt.joint_names.end());
  if(names.size()!=jt.joint_names.size()) throw std::invalid_argument("duplicate_residual_joints");
  const double sign=progress.back()>progress.front()?1.0:-1.0;
  double previous=-1;
  for(size_t i=0;i<jt.points.size();++i) {
    const auto& p=jt.points[i];const double t=rclcpp::Duration(p.time_from_start).seconds();
    if(p.positions.size()!=jt.joint_names.size() || !std::isfinite(progress[i]) ||
        t<0 || t<=previous || (i && sign*(progress[i]-progress[i-1]) < -1e-8))
      throw std::invalid_argument("nonmonotonic_or_malformed_residual_path");
    for(double q:p.positions) if(!std::isfinite(q)) throw std::invalid_argument("nonfinite_residual_joint");
    previous=t;
  }
  const double low=std::min(progress.front(),progress.back()),high=std::max(progress.front(),progress.back());
  if(high-low<1e-9 || s0<low-1e-8 || s1>high+1e-8)
    throw std::invalid_argument("residual_outside_retained_parent_interval");
  const auto locate=[&](double value) {
    if(std::abs(value-progress.front())<1e-8) return 0.0;
    if(std::abs(value-progress.back())<1e-8) return double(progress.size()-1);
    for(size_t i=1;i<progress.size();++i) {
      const double span=sign*(progress[i]-progress[i-1]);
      if(span>1e-12 && sign*(value-progress[i-1])>=-1e-12 && sign*(progress[i]-value)>=-1e-12)
        return double(i-1)+std::clamp((value-progress[i-1])/(progress[i]-progress[i-1]),0.0,1.0);
    }
    throw std::invalid_argument("residual_boundary_not_in_parent");
  };
  const double begin=locate(sign>0?s0:s1),end=locate(sign>0?s1:s0);
  const auto at=[&](double index) {
    const size_t a=std::min(size_t(index),jt.points.size()-1),b=std::min(a+1,jt.points.size()-1);
    const double f=index-double(a);auto p=jt.points[a];
    for(size_t j=0;j<p.positions.size();++j) p.positions[j]+=(jt.points[b].positions[j]-p.positions[j])*f;
    const double ta=rclcpp::Duration(jt.points[a].time_from_start).seconds();
    const double tb=rclcpp::Duration(jt.points[b].time_from_start).seconds();
    p.time_from_start=rclcpp::Duration::from_seconds(ta+f*(tb-ta));
    p.velocities.clear();p.accelerations.clear();p.effort.clear();return p;
  };
  const auto slice=[&](double a,double b) {
    auto out=parent;auto& points=out.trajectory_.joint_trajectory.points;points.clear();
    points.push_back(at(a));
    for(size_t i=size_t(std::floor(a))+1;double(i)<b-1e-10;++i) points.push_back(at(double(i)));
    if(b-a>1e-10) points.push_back(at(b));
    const auto origin=rclcpp::Duration(points.front().time_from_start);
    for(auto& p:points) p.time_from_start=rclcpp::Duration(p.time_from_start)-origin;
    out.trajectory_.joint_trajectory.header.stamp=builtin_interfaces::msg::Time{};
    return out;
  };
  return {slice(0,begin),slice(begin,end),slice(end,double(jt.points.size()-1))};
}

// Retiming may slow a retained segment but must never accelerate it beyond its
// parent timing or requested TCP speed. Remove only EXACT consecutive duplicate
// positions before IPTP: it assigns zero duration to stationary edges. Their
// elapsed time is carried into the adjacent moving edge, never discarded. This
// is retiming, not dwell playback; a wholly stationary slice remains a hold.
enum class RetainedTimingPolicy { PreserveProcessTiming, TransitJointLimits };
inline ResidualPlan retimeResidualTrajectory(ResidualPlan path,
    const moveit::core::RobotModelConstPtr& model,const std::string& group,
    const std::string& tcp,double speed,double velocity,double acceleration,
    RetainedTimingPolicy policy=RetainedTimingPolicy::PreserveProcessTiming) {
  auto& jt=path.trajectory_.joint_trajectory;
  if(!model || !model->getJointModelGroup(group) || !model->hasLinkModel(tcp) ||
      jt.points.empty() || !(speed>0) || !std::isfinite(speed) ||
      !std::isfinite(velocity) || velocity<=0 || velocity>1 ||
      !std::isfinite(acceleration) || acceleration<=0 || acceleration>1)
    throw std::invalid_argument("residual_timing_inputs");
  int64_t previous=-1;
  for(const auto& p:jt.points) {
    const auto t=rclcpp::Duration(p.time_from_start).nanoseconds();
    if(p.positions.size()!=jt.joint_names.size() || t<0 || t<=previous)
      throw std::invalid_argument("residual_timing_path_layout_or_time");
    for(double q:p.positions) if(!std::isfinite(q))
      throw std::invalid_argument("nonfinite_residual_joint");
    previous=t;
  }
  const auto origin=rclcpp::Duration(jt.points.front().time_from_start);
  for(auto& p:jt.points) p.time_from_start=rclcpp::Duration(p.time_from_start)-origin;
  const auto stop=[&](auto& p) {
    p.velocities.assign(jt.joint_names.size(),0.0);
    p.accelerations.assign(jt.joint_names.size(),0.0);p.effort.clear();
  };
  moveit::core::RobotState start(model);start.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(path.start_state_,start);
  start.setVariablePositions(jt.joint_names,jt.points.front().positions);start.update();
  start=stationaryState(start);
  moveit::core::robotStateToRobotStateMsg(start,path.start_state_);
  if(jt.points.size()==1) {
    stop(jt.points.front());return path;
  }
  const auto last=jt.points.back();
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> distinct;
  distinct.push_back(jt.points.front());
  for(size_t i=1;i<jt.points.size();++i) {
    if(jt.points[i].positions==distinct.back().positions) {
      // Keep the origin at zero. Leading duplicates are charged to the first
      // moving edge; interior/trailing duplicates to the preceding edge.
      if(distinct.size()>1) distinct.back().time_from_start=jt.points[i].time_from_start;
    } else distinct.push_back(jt.points[i]);
  }
  if(distinct.size()==1) {
    jt.points={distinct.front(),last};
    for(auto& p:jt.points) stop(p);
    return path;
  }
  jt.points=std::move(distinct);
  // Recompute derivatives for stopped residual boundaries, not parent speeds.
  for(auto& p:jt.points) {p.velocities.clear();p.accelerations.clear();p.effort.clear();}
  const auto original=jt.points;
  robot_trajectory::RobotTrajectory trajectory(model,group);
  trajectory.setRobotTrajectoryMsg(start,path.trajectory_);
  trajectory_processing::IterativeParabolicTimeParameterization timing;
  if(!timing.computeTimeStamps(trajectory,velocity,acceleration))
    throw std::runtime_error("residual_retiming_failed");
  if(trajectory.getWayPointCount()!=original.size())
    throw std::runtime_error("residual_retiming_changed_waypoint_count");
  double scale=1.0;
  for(size_t i=1;i<trajectory.getWayPointCount();++i) {
    const double dt=trajectory.getWayPointDurationFromPrevious(i);
    if(!(dt>0) || !std::isfinite(dt)) throw std::runtime_error("residual_retiming_zero_duration");
    const double old_dt=(rclcpp::Duration(original[i].time_from_start)-rclcpp::Duration(original[i-1].time_from_start)).seconds();
    const double distance=(trajectory.getWayPoint(i).getGlobalLinkTransform(tcp).translation()-
        trajectory.getWayPoint(i-1).getGlobalLinkTransform(tcp).translation()).norm();
    if(policy==RetainedTimingPolicy::PreserveProcessTiming)
      scale=std::max({scale,old_dt/dt,distance/(speed*dt)});
  }
  // Scale before serializing to integer nanoseconds. Scaling already-rounded
  // timestamps amplifies truncation and can shorten the retained time budget.
  for(size_t i=0;i<trajectory.getWayPointCount();++i)
    trajectory.setWayPointDurationFromPrevious(i,trajectory.getWayPointDurationFromPrevious(i)*scale);
  trajectory.getRobotTrajectoryMsg(path.trajectory_);
  previous=-1;
  for(auto& p:path.trajectory_.joint_trajectory.points) {
    const auto stamp=rclcpp::Duration(p.time_from_start).nanoseconds();
    if(stamp<=previous) throw std::runtime_error("residual_retiming_nonincreasing_output_time");
    previous=stamp;
    for(auto& v:p.velocities) v/=scale;
    for(auto& a:p.accelerations) a/=(scale*scale);
  }
  return path;
}

// Reuse the geometry/branch, but discard process/retract timing for a transit.
// IPTP enforces the same joint velocity/acceleration scales as normal PTP.
inline ResidualPlan retimeTransitTrajectory(ResidualPlan path,
    const moveit::core::RobotModelConstPtr& model,const std::string& group,
    const std::string& tcp,double velocity,double acceleration) {
  return retimeResidualTrajectory(std::move(path),model,group,tcp,1.,velocity,acceleration,
      RetainedTimingPolicy::TransitJointLimits);
}

inline ResidualPlan joinResidualPlans(const ResidualPlan& a,const ResidualPlan& b) {
  auto out=a;out.trajectory_=spliceStoppedTrajectories(a.trajectory_,b.trajectory_);return out;
}

// Pilz may collapse sub-milliradian goals to its start. Preserve BOTH actual
// endpoints and retime against joint limits; the caller checks the full path.
inline ResidualPlan exactShortJointConnector(const moveit::core::RobotState& from,
    const moveit::core::RobotState& to,const std::string& group,const std::string& tcp,
    double velocity,double acceleration) {
  const auto* jmg=from.getJointModelGroup(group);
  if(!jmg||from.getRobotModel()!=to.getRobotModel()) throw std::invalid_argument("short_connector_model");
  ResidualPlan p;moveit::core::robotStateToRobotStateMsg(from,p.start_state_);
  auto& jt=p.trajectory_.joint_trajectory;jt.joint_names=jmg->getVariableNames();
  trajectory_msgs::msg::JointTrajectoryPoint a,b;
  from.copyJointGroupPositions(jmg,a.positions);to.copyJointGroupPositions(jmg,b.positions);
  for(size_t i=0;i<a.positions.size();++i) if(!std::isfinite(a.positions[i])||!std::isfinite(b.positions[i])||
      std::abs(a.positions[i]-b.positions[i])>.001) throw std::invalid_argument("short_connector_delta");
  b.time_from_start=rclcpp::Duration::from_seconds(.02);jt.points={a,b};
  return retimeTransitTrajectory(std::move(p),from.getRobotModel(),group,tcp,velocity,acceleration);
}
} // namespace hb_robot_skills::motion
