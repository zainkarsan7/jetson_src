#include "hb_robot_skills/motion/ompl_simplification.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/guided_transit_bridge.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/stationary_state.hpp"
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <chrono>
#include <limits>

namespace hb_robot_skills::motion {
namespace {
// OMPL renamed the random shortcut operation in newer releases. Keep the
// deployed operation and bounds; allow the same source to build on Humble's
// older OMPL when validating locally.
template<class Simplifier>
auto shortcutCompat(Simplifier& simplifier,ompl::geometric::PathGeometric& path,int)
    -> decltype(simplifier.partialShortcutPath(path,48,12,1.0,0.005)) {
  return simplifier.partialShortcutPath(path,48,12,1.0,0.005);
}
template<class Simplifier>
auto shortcutCompat(Simplifier& simplifier,ompl::geometric::PathGeometric& path,long)
    -> decltype(simplifier.shortcutPath(path,48,12,1.0,0.005)) {
  return simplifier.shortcutPath(path,48,12,1.0,0.005);
}
}
MoveGroup::Plan simplifyOmplTransit(const MoveGroup::Plan& input,const std::string& group,
    const TransitPlannerOptions& options,const rclcpp::Logger& logger) try {
  namespace ob=ompl::base;namespace og=ompl::geometric;
  using Clock=std::chrono::steady_clock;
  if(!options.ompl_simplify || !options.scene || options.ompl_simplify_time_s<=0) return input;
  const auto& jt=input.trajectory_.joint_trajectory;
  if(jt.points.size()<3 || jt.joint_names.empty() ||
      !input.trajectory_.multi_dof_joint_trajectory.points.empty()) return input;
  std::string why;
  if(!checkedJointPath(input.trajectory_,options.scene,group,why,options.guided_check_step_rad)) return input;
  const auto started=Clock::now();
  const double budget=PlanningBudgetScope::slice(options.ompl_simplify_time_s,"OMPL simplification");
  const auto expired=[&] {PlanningBudgetScope::check("OMPL simplification");
    return std::chrono::duration<double>(Clock::now()-started).count()>=budget;};
  const auto model=options.scene->getRobotModel();
  auto state=options.scene->getCurrentState();
  moveit::core::robotStateMsgToRobotState(input.start_state_,state);
  const size_t n=jt.joint_names.size();
  auto space=std::make_shared<ob::RealVectorStateSpace>(n);
  ob::RealVectorBounds bounds(n);
  for(size_t j=0;j<n;++j) {
    double lo=jt.points.front().positions.at(j),hi=lo;
    for(const auto& p:jt.points) {lo=std::min(lo,p.positions.at(j));hi=std::max(hi,p.positions.at(j));}
    // Linear shortcuts cannot introduce a new winding or leave this envelope.
    bounds.setLow(j,lo-1e-9);bounds.setHigh(j,hi+1e-9);
  }
  space->setBounds(bounds);
  auto si=std::make_shared<ob::SpaceInformation>(space);
  si->setStateValidityChecker([&](const ob::State* sample) {
    if(expired()) return false;
    const auto* q=sample->as<ob::RealVectorStateSpace::StateType>();
    for(size_t j=0;j<n;++j) state.setVariablePosition(jt.joint_names[j],q->values[j]);
    state.update();
    return state.satisfiesBounds() && options.scene->isStateFeasible(state) &&
        !options.scene->isStateColliding(state,group);
  });
  si->setStateValidityCheckingResolution(std::min(0.01,
      options.guided_check_step_rad/std::max(space->getMaximumExtent(),1e-9)));
  si->setup();og::PathGeometric path(si);ob::ScopedState<> q(space);
  for(const auto& p:jt.points) {for(size_t j=0;j<n;++j) q[j]=p.positions[j];path.append(q.get());}
  // Try long chords deterministically before spending time on random local
  // shortcuts. Replacing a subpath by its checked joint-space chord cannot
  // increase any joint's travel. The endpoints and winding stay fixed.
  unsigned long_checks=0,long_shortcuts=0,passes=0;
  const auto tryChord=[&](size_t a,size_t b) {
    if(b<=a+1 || expired()) return false;
    ++long_checks;
    if(!si->checkMotion(path.getState(a),path.getState(b))) return false;
    og::PathGeometric shortened(si);
    for(size_t i=0;i<=a;++i) shortened.append(path.getState(i));
    for(size_t i=b;i<path.getStateCount();++i) shortened.append(path.getState(i));
    path=shortened;
    ++long_shortcuts;
    return true;
  };
  // Full route first, then successively smaller spans. Bound both collision
  // work and the number of pairs; a long sampled path must not cause O(N^2)
  // shortcut attempts on the Jetson.
  for(size_t span=path.getStateCount()-1;span>=2 && long_checks<48 && !expired();) {
    for(size_t a=0;a+span<path.getStateCount() && long_checks<48 && !expired();) {
      if(tryChord(a,a+span)) break;
      a+=std::max<size_t>(1,span/2);
    }
    if(path.getStateCount()<=2) break;
    span=std::min(span/2,path.getStateCount()-1);
  }
  const auto travelCost=[&](const og::PathGeometric& geometric) {
    MoveGroup::Plan sparse;
    auto& t=sparse.trajectory_.joint_trajectory;t.joint_names=jt.joint_names;
    for(size_t i=0;i<geometric.getStateCount();++i) {
      const auto* p=geometric.getState(i)->as<ob::RealVectorStateSpace::StateType>();
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(p->values,p->values+n);t.points.push_back(std::move(point));
    }
    return guidedRouteCost(sparse);
  };
  og::PathSimplifier simplifier(si);
  double best_cost=travelCost(path);
  // Retain only passes that improve our joint-travel objective, not merely
  // OMPL's Euclidean path length. A non-improving random pass cannot discard
  // an earlier improvement. No spline smoothing or unvalidated geometry.
  for(unsigned empty=0;passes<6 && empty<2 && path.getStateCount()>2 && !expired();++passes) {
    og::PathGeometric trial(path);
    simplifier.reduceVertices(trial,64,16,1.0);
    if(!expired()) shortcutCompat(simplifier,trial,0);
    const double cost=travelCost(trial);
    if(cost<best_cost-1e-6) {path=trial;best_cost=cost;empty=0;}
    else ++empty;
  }
  MoveGroup::Plan candidate=input;
  auto& output=candidate.trajectory_.joint_trajectory;
  output.points.clear();output.header.stamp=builtin_interfaces::msg::Time{};
  for(size_t i=0;i<path.getStateCount();++i) {
    const auto* b=path.getState(i)->as<ob::RealVectorStateSpace::StateType>();
    const auto* a=path.getState(i?i-1:0)->as<ob::RealVectorStateSpace::StateType>();
    double max_delta=0;for(size_t j=0;j<n;++j) max_delta=std::max(max_delta,std::abs(b->values[j]-a->values[j]));
    const size_t steps=i?std::max<size_t>(1,std::ceil(max_delta/options.guided_check_step_rad)):1;
    for(size_t k=1;k<=steps;++k) {
      trajectory_msgs::msg::JointTrajectoryPoint p;
      for(size_t j=0;j<n;++j) p.positions.push_back(a->values[j]+(b->values[j]-a->values[j])*double(k)/steps);
      if(!output.points.empty() && p.positions==output.points.back().positions) continue;
      p.time_from_start=rclcpp::Duration::from_seconds(output.points.size()*0.01);
      output.points.push_back(std::move(p));
    }
  }
  if(output.points.size()<2 || output.points.front().positions!=jt.points.front().positions ||
      output.points.back().positions!=jt.points.back().positions) {
    // Floating-point interpolation of the final point is allowed only within
    // roundoff; put the exact requested endpoints back before validation.
    if(output.points.size()<2) return input;
    for(size_t j=0;j<n;++j) if(std::abs(output.points.front().positions[j]-jt.points.front().positions[j])>1e-10 ||
        std::abs(output.points.back().positions[j]-jt.points.back().positions[j])>1e-10) return input;
    output.points.front().positions=jt.points.front().positions;output.points.back().positions=jt.points.back().positions;
  }
  state.setVariablePositions(jt.joint_names,jt.points.front().positions);state.update();
  state=stationaryState(state);
  moveit::core::robotStateToRobotStateMsg(state,candidate.start_state_);
  robot_trajectory::RobotTrajectory trajectory(model,group);
  trajectory.setRobotTrajectoryMsg(state,candidate.trajectory_);
  trajectory_processing::IterativeParabolicTimeParameterization timing;
  if(!timing.computeTimeStamps(trajectory,options.velocity_scaling,options.acceleration_scaling)) return input;
  trajectory.getRobotTrajectoryMsg(candidate.trajectory_);
  const double before=guidedRouteCost(input),after=guidedRouteCost(candidate);
  bool valid=checkedJointPath(candidate.trajectory_,options.scene,group,why,options.guided_check_step_rad);
  if(valid && options.validate && !options.validate(candidate)) {valid=false;why="application_validation";}
  const bool accept=valid && after<before-1e-6;
  // Report the physical excursion too: lower joint travel alone does not prove
  // a lower torch path. This is diagnostic, not an added rejection threshold.
  const auto peakZ=[&](const MoveGroup::Plan& plan) {
    if(!model->hasLinkModel(options.guide_link)) return std::numeric_limits<double>::quiet_NaN();
    double peak=-std::numeric_limits<double>::infinity();
    for(const auto& p:plan.trajectory_.joint_trajectory.points) {
      state.setVariablePositions(jt.joint_names,p.positions);state.update();
      peak=std::max(peak,state.getGlobalLinkTransform(options.guide_link).translation().z());
    }
    return peak;
  };
  const double z_before=peakZ(input),z_after=peakZ(candidate);
  RCLCPP_INFO(logger,"[OMPL SIMPLIFY] accepted=%d cost=%.3f->%.3f excess_rad=%.3f->%.3f points=%zu->%zu "
      "long_shortcuts=%u/%u passes=%u budget_ms=%.0f elapsed_ms=%.1f peak_z_m=%.3f->%.3f link=%s frame=%s "
      "predicate=%s endpoints=fixed winding=retained collision_checks=unchanged",
      int(accept),before,after,maximumExcessJointTravel(input.trajectory_),maximumExcessJointTravel(candidate.trajectory_),
      jt.points.size(),candidate.trajectory_.joint_trajectory.points.size(),long_shortcuts,long_checks,passes,1000*budget,
      1000*std::chrono::duration<double>(Clock::now()-started).count(),z_before,z_after,options.guide_link.c_str(),
      model->getModelFrame().c_str(),valid?(accept?"improved":"not_improved"):why.c_str());
  return accept?candidate:input;
} catch(const PlanningInterrupted&) { throw; }
catch(const std::exception& error) {
  RCLCPP_WARN(logger,"[OMPL SIMPLIFY] retained_original=1 predicate=simplifier_exception detail=%s",error.what());
  return input;
}
}
