#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/motion/residual_trajectory.hpp"
#include "hb_robot_skills/motion/flange_lead_in.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/torch_axis_geometry.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include <iomanip>
#include <sstream>

namespace hb_robot_skills {
void CutProfileServer::planRetainedResidual(const CutProfile::Goal& goal,CutProfile::Result& result,
    const TaskState& versions,const moveit::core::RobotState& actual,
    const planning_scene::PlanningSceneConstPtr& baseline,const std::function<bool()>& canceled) {
  const auto check=[&] {if(canceled && canceled()) throw std::runtime_error("recut_reuse_canceled");};
  check();
  if(goal.intervals.size()!=1) throw std::runtime_error("one_residual_interval_required");
  const auto found=stored_plans_.find(goal.parent_plan_id);
  if(found==stored_plans_.end()) throw std::runtime_error("retained_parent_missing");
  // Copy before inserting: unordered_map insertion may invalidate references.
  auto stored=found->second;
  if(stored.cut_id!=goal.cut_id || !hb_robot::recovery::sameVersions(stored.versions,versions) ||
      stored.versions.scene_id!=versions.scene_id || stored.versions.cut_environment_id!=versions.cut_environment_id)
    throw std::runtime_error("retained_parent_identity_changed");
  const auto& interval=goal.intervals.front();
  const auto old=std::find_if(stored.executable.cuts.begin(),stored.executable.cuts.end(),
      [&](const auto& cut){return cut.name==interval.segment_id;});
  if(old==stored.executable.cuts.end() || !old->transit_out)
    throw std::runtime_error("retained_feature_or_return_missing");
  if(relocalize_cut_ && (!stored.station || !cutContextReady(stored.local_context) ||
      !localBaselineMatches(stored.local_context,versions)))
    throw std::runtime_error("retained_local_measurement_missing_or_invalid");
  const auto feature=std::find_if(stored.geometry.cut_features.begin(),stored.geometry.cut_features.end(),
      [&](const auto& f){return f.name==interval.segment_id;});
  if(feature==stored.geometry.cut_features.end()) throw std::runtime_error("retained_feature_geometry_missing");
  auto cut=*old;
  motion::restoreCanonicalCut(cut);
  // Each approved residual gets its own bounded retry, never an inherited spent
  // retry. Entry preparation restores the flange recipe for a full [0,1] recut;
  // partial flange intervals and webs retain forward-only residual entry.
  cut.flange_retry_used=false;
  cut.residual_arc_retry=true;cut.residual_retry_exhausted=false;
  const auto model=move_group_->getRobotModel();const auto* jmg=model->getJointModelGroup(planning_group_);
  auto scene=localCutScene(baseline,stored.local_context);
  const auto transit_scene=motion::workpieceTransitScene(scene,get_parameter("transit.workpiece_clearance_m").as_double());
  const auto validate=[&](const auto& path,const char* phase) {
    check();std::string why;
    if(!motion::checkedJointPath(path.trajectory_,scene,planning_group_,why))
      throw std::runtime_error(std::string("phase=")+phase+" predicate="+why);
  };
  validate(cut.transit_in,"parent_transit_in");validate(cut.process.approach,"parent_approach");
  validate(cut.process.cut,"parent_cut");validate(cut.process.retract,"parent_retract");
  validate(*cut.transit_out,"parent_transit_out");
  double parent_s0=0,parent_s1=1;
  if(!stored.intervals.empty()) {
    if(stored.intervals.size()!=1 || stored.intervals.front().segment_id!=interval.segment_id)
      throw std::runtime_error("retained_parent_interval_ambiguous");
    parent_s0=stored.intervals.front().s0;parent_s1=stored.intervals.front().s1;
  }
  // Geometric progress along the original, corrected tool path. Map the actual
  // surface-axis trace to its declared ORIGINAL-feature interval; never use the
  // number of trajectory samples or elapsed time as spatial progress.
  const auto& jt=cut.process.cut.trajectory_.joint_trajectory;
  moveit::core::RobotState sample(model);sample.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(cut.process.cut.start_state_,sample);
  Eigen::Isometry3d pose;std::string frame;
  if(cutContextReady(stored.local_context)) {
    tf2::fromMsg(stored.local_context.estimate.pose,pose);frame=stored.local_context.estimate.header.frame_id;
  } else {
    const auto ref=latestWorkpieceReference();if(!ref) throw std::runtime_error("reference_missing");
    tf2::fromMsg(ref->estimate.pose,pose);frame=ref->estimate.header.frame_id;
  }
  if(!scene->knowsFrameTransform(frame)) throw std::runtime_error("retained_feature_frame_unresolved");
  pose=scene->getFrameTransform(frame)*pose;
  const Eigen::Vector3d surface=pose*Eigen::Vector3d(feature->start.x(),feature->start.y(),0);
  const Eigen::Vector3d normal=pose.linear()*Eigen::Vector3d(feature->outward_normal.x(),feature->outward_normal.y(),0).normalized();
  const Eigen::Vector3d tangent=pose.linear()*Eigen::Vector3d(feature->end.x()-feature->start.x(),feature->end.y()-feature->start.y(),0).normalized();
  std::vector<double> progress;
  for(const auto& p:jt.points) {
    check();sample.setVariablePositions(jt.joint_names,p.positions);sample.update();
    const auto hit=motion::torchSurfaceIntersection(sample.getGlobalLinkTransform(plasma_link_),surface,normal);
    if(!hit) throw std::runtime_error("retained_torch_axis_does_not_intersect_surface");
    progress.push_back((hit->point-surface).dot(tangent));
  }
  if(progress.size()<2 || std::abs(progress.back()-progress.front())<1e-7)
    throw std::runtime_error("retained_process_has_no_spatial_extent");
  const double origin=progress.front(),extent=progress.back()-origin;
  const double start=extent>0?parent_s0:parent_s1,finish=extent>0?parent_s1:parent_s0;
  for(auto& s:progress) s=start+(s-origin)/extent*(finish-start);
  cut.flange_tail_eligible=extent>0 ? interval.s1>=1.-1e-8 : interval.s0<=1e-8;
  const auto parts=motion::splitResidualTrajectory(cut.process.cut,progress,interval.s0,interval.s1);
  const auto retained_cut=cut.process.cut;
  const auto timed=[&](auto p,double speed,const char* phase) {
    check();const auto& input=p.trajectory_.joint_trajectory.points;
    const auto input_count=input.size();
    const double parent_s=(rclcpp::Duration(input.back().time_from_start)-
        rclcpp::Duration(input.front().time_from_start)).seconds();
    motion::ResidualPlan out;
    try {
      out=motion::retimeResidualTrajectory(std::move(p),model,planning_group_,plasma_link_,
          speed,transit_velocity_scaling_,transit_acceleration_scaling_);
    } catch(const std::exception& error) {
      throw std::runtime_error(std::string("phase=")+phase+" predicate="+error.what());
    }
    const auto& points=out.trajectory_.joint_trajectory.points;
    const bool hold=std::all_of(points.begin(),points.end(),
        [&](const auto& point){return point.positions==points.front().positions;});
    RCLCPP_INFO(get_logger(),
        "[RECUT TIMING] feature=%s phase=%s input_points=%zu output_points=%zu stationary_hold=%d parent_duration_s=%.6f retimed_duration_s=%.6f geometry=retained",
        interval.segment_id.c_str(),phase,input_count,points.size(),int(hold),parent_s,
        rclcpp::Duration(points.back().time_from_start).seconds());
    return out;
  };
  // Approach/retract connections follow the previously checked cut with torch
  // OFF and height HOME. No IK, no new branch, no home/station graph search.
  const auto prefix=timed(parts[0],cut.parameters.approach_vel_m_s,"prefix");
  cut.process.cut=timed(parts[1],cut.parameters.cut_speed_m_s,"cut");
  const auto suffix=timed(parts[2],cut.parameters.retract_vel_m_s,"suffix");
  cut.process.approach=motion::joinResidualPlans(cut.process.approach,prefix);
  // Keep a complete checked exit even when execution holds locally between
  // residuals. Recovery/defer can still traverse it to the saved station.
  cut.transit_out=motion::joinResidualPlans(motion::joinResidualPlans(suffix,cut.process.retract),*cut.transit_out);
  const auto hold=[&](const auto& path,bool at_end) {
    auto p=path;auto& points=p.trajectory_.joint_trajectory.points;
    auto point=at_end?points.back():points.front();point.time_from_start={};
    point.velocities.assign(point.positions.size(),0.);point.accelerations.assign(point.positions.size(),0.);point.effort.clear();
    points={point};return motion::retimeTransitTrajectory(p,model,planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_);
  };
  cut.process.retract=hold(cut.process.cut,true);
  cut.retain_residual_exit=goal.retain_residual_exit;
  bool local_connection=false;
  const StoredPlan* previous_hold=nullptr;
  for(const auto& item:stored_plans_) {
    const auto& prior=item.second;
    if(prior.residual_hold_reached&&prior.parent_id==goal.parent_plan_id&&prior.cut_id==goal.cut_id&&
        prior.intervals.size()==1&&prior.intervals.front().segment_id==interval.segment_id&&
        hb_robot::recovery::sameVersions(prior.versions,versions)) {
      const auto end=getFinalState(prior.executable.cuts.front().process.cut);
      double dq=0.;for(const auto& name:jmg->getVariableNames()) dq=std::max(dq,std::abs(actual.getVariablePosition(name)-end.getVariablePosition(name)));
      if(dq<.001) {previous_hold=&prior;break;}
    }
  }
  if(previous_hold) {
    const auto& previous=previous_hold->intervals.front();
    const double from_s=extent>0?previous.s1:previous.s0,to_s=extent>0?interval.s0:interval.s1;
    auto connection=hold(cut.process.cut,false);
    if(std::abs(from_s-to_s)>1e-9) {
      connection=motion::splitResidualTrajectory(retained_cut,progress,std::min(from_s,to_s),std::max(from_s,to_s))[1];
      if((to_s-from_s)*extent<0) connection.trajectory_=motion::reverseStoppedTrajectory(
          motion::retimeTransitTrajectory(connection,model,planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_).trajectory_);
      connection=motion::retimeTransitTrajectory(connection,model,planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_);
    }
    auto intended=actual;intended.setVariablePositions(connection.trajectory_.joint_trajectory.joint_names,
        connection.trajectory_.joint_trajectory.points.front().positions);intended.update();
    const auto settle=motion::exactShortJointConnector(actual,intended,planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_);
    cut.transit_in=motion::joinResidualPlans(settle,connection);
    cut.process.approach=hold(cut.process.cut,false);local_connection=true;
    RCLCPP_INFO(get_logger(),"[RECUT SAME LINE] feature=%s from_s=%.6f to_s=%.6f torch=OFF height=HOME route=retained_cut_branch station_detour=0 approval=required",
        interval.segment_id.c_str(),from_s,to_s);
  }
  moveit::core::RobotState entry(model);entry.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(cut.transit_in.start_state_,entry);
  entry.setVariablePositions(cut.transit_in.trajectory_.joint_trajectory.joint_names,
      cut.transit_in.trajectory_.joint_trajectory.points.front().positions);entry.update();
  bool connected=false;
  if(!local_connection&&actual.distance(entry,jmg)>=0.005) {
    // Usually already at the saved station. If not, connect only actual->saved
    // start; retain the complete parent route beyond that point.
    const auto connection=relocalizer_ ?
        std::optional<CutRelocalizer::Plan>(relocalizer_->transit(actual,entry,scene,canceled)) :
        planToState(actual,entry);
    if(!connection) throw std::runtime_error("actual_to_retained_start_connection_failed");
    validate(*connection,"actual_to_retained_start");
    cut.transit_in=motion::joinResidualPlans(*connection,cut.transit_in);connected=true;
  }
  validate(cut.transit_in,"station_to_entry");validate(cut.process.approach,"residual_entry");
  validate(cut.process.cut,"residual_cut");validate(cut.process.retract,"residual_exit");
  validate(*cut.transit_out,"return_saved_station");
  for(const auto* path:{&cut.transit_in,&*cut.transit_out}) {
    std::string why;
    if(!motion::checkedJointPath(path->trajectory_,transit_scene,planning_group_,why))
      throw std::runtime_error("retained_transit_clearance: "+why);
  }
  if(stored.station) {
    CutRelocalizer::Plan home;home.start_state_=stored.local_context.home_start;home.trajectory_=stored.local_context.home_trajectory;
    if(!relocalizer_->transitPathValid(home,baseline,stored.local_context,true))
      throw std::runtime_error("retained_station_home_route_invalid");
  }
  TaskState live;
  if(!taskPermitsExecution(&live) || !hb_robot::recovery::sameVersions(versions,live) ||
      versions.scene_id!=live.scene_id || versions.cut_environment_id!=live.cut_environment_id)
    throw std::runtime_error("authorization_changed_during_recut_reuse");
  const std::string id="cut_recut_"+std::to_string(now().nanoseconds())+"_"+std::to_string(++next_plan_);
  stored.executable.plan_id=id;stored.executable.cuts={std::move(cut)};
  stored.parent_id=goal.parent_plan_id;stored.intervals=goal.intervals;
  stored.consumed=false;stored.superseded=false;stored.localization_started=false;stored.retained_residual=true;
  stored.residual_hold_reached=false;
  if(stored.station) {
    stored.local_context.source_plan_id=id;
    stored.station->context.source_plan_id=id;
    // Keep context_id/stamp: this is the SAME measurement, not a fresh fit.
  }
  const auto& ready=stored.executable.cuts.front();
  moveit_msgs::msg::DisplayTrajectory display;display.model_id=model->getName();display.trajectory_start=ready.transit_in.start_state_;
  for(const auto* p:{&ready.transit_in,&ready.process.approach,&ready.process.cut,&ready.process.retract})
    display.trajectory.push_back(p->trajectory_);
  if(!ready.retain_residual_exit) display.trajectory.push_back(ready.transit_out->trajectory_);
  display_traj_pub_->publish(display);
  check();
  stored_plans_.emplace(id,std::move(stored));
  result.success=true;result.cut_id=goal.cut_id;result.parent_plan_id=goal.parent_plan_id;result.plan_id=id;
  result.batch_id="recut_reuse_"+id;result.required_segments={interval.segment_id};
  hb_robot_interfaces::msg::CutFeaturePlan feature_result;
  feature_result.feature_id=interval.segment_id;feature_result.plan_id=id;
  feature_result.status=hb_robot_interfaces::msg::CutFeaturePlan::READY;feature_result.relocalize_cut=relocalize_cut_;
  feature_result.message="Retained parent station, correction and transits; residual retimed; separate approval required";
  result.feature_plans={feature_result};result.message=feature_result.message;
  RCLCPP_INFO(get_logger(),
      "[RECUT REUSE] plan=%s parent=%s feature=%s s0=%.6f s1=%.6f station=retained correction=retained transits=retained actual_start_connector=%d prefix_points=%zu cut_points=%zu suffix_points=%zu graph_search=0 station_sampling=0 approval=required",
      id.c_str(),goal.parent_plan_id.c_str(),interval.segment_id.c_str(),interval.s0,interval.s1,int(connected),
      parts[0].trajectory_.joint_trajectory.points.size(),parts[1].trajectory_.joint_trajectory.points.size(),parts[2].trajectory_.joint_trajectory.points.size());
}
} // namespace hb_robot_skills
