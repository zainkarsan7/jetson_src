#pragma once
#include "hb_robot_skills/laser_line_evidence.hpp"
#include "hb_robot_skills/laser_planning_diagnostics.hpp"
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/workpiece_transit_scene.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/stationary_state.hpp"
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf2_ros/buffer.h>
#include <hb_robot_interfaces/action/inspect_cut.hpp>
#include <deque>
#include <mutex>
#include <set>
#include <map>
#include <moveit/kinematics_base/kinematics_base.h>

namespace hb_robot_skills {
using LaserPlan=moveit::planning_interface::MoveGroupInterface::Plan;
struct LaserSweepPlan {
  LaserLineGeometry geometry;
  std::vector<LaserPlan> legs; // station->start, measured LIN, end->same station
  double cross_track_offset=0.;
  double standoff=0.;
};
struct LaserSweepSeed {std::string name;moveit::core::RobotState state;};
struct LaserStationSearch {
  std::function<std::vector<moveit::core::RobotState>(const robot_trajectory::RobotTrajectory&)> candidates;
  std::function<bool(const LaserSweepPlan&,const moveit::core::RobotState&)> accept;
};

struct LaserIKClosestRejection {
  bool present=false,bounds_ok=false;
  double score=0.,station_delta=0.,step_delta=0.;
  std::string station_joint,step_joint;
  void consider(bool bounds,double station,double step,const std::string& joint,
      const std::string& adjacent,double station_limit,double step_limit,bool check_step) {
    const double violation=std::max(std::max(0.,station/station_limit-1.),
        check_step?std::max(0.,step/step_limit-1.):0.);
    const double candidate=(bounds?0.:1e6)+violation;
    if(!present||candidate<score) {
      present=true;bounds_ok=bounds;score=candidate;station_delta=station;step_delta=step;
      station_joint=joint;step_joint=adjacent;
    }
  }
};

inline double laserJointDelta(const moveit::core::RobotState& a,const moveit::core::RobotState& b,
    const moveit::core::JointModelGroup* group) {
  double result=0;
  // Unwrapped differences deliberately reject a full revolution/configuration flip.
  for(const auto& name:group->getVariableNames())
    result=std::max(result,std::abs(a.getVariablePosition(name)-b.getVariablePosition(name)));
  return result;
}

inline const moveit::core::LinkModel* rigidAssembly(const moveit::core::LinkModel* link) {
  while(link && link->getParentJointModel() &&
        link->getParentJointModel()->getType()==moveit::core::JointModel::FIXED && link->getParentLinkModel())
    link=link->getParentLinkModel();
  return link;
}

// KDL may return the same physical solution one turn away from its seed.
// Select only equivalent angles inside the actual URDF bounds; all subsequent
// unwrapped travel, collision and continuity checks remain unchanged.
inline void laserNearestEquivalent(moveit::core::RobotState& state,
    const moveit::core::RobotState& seed,const moveit::core::JointModelGroup* group) {
  for(const auto* joint:group->getActiveJointModels()) {
    if(joint->getType()!=moveit::core::JointModel::REVOLUTE || joint->getVariableCount()!=1) continue;
    const auto& name=joint->getVariableNames().front();const auto& bounds=joint->getVariableBounds().front();
    const double q=state.getVariablePosition(name),near=seed.getVariablePosition(name);
    double best=q;
    const int centre=static_cast<int>(std::round((near-q)/(2*M_PI)));
    for(int k=centre-1;k<=centre+1;++k) {
      const double candidate=q+2*M_PI*k;
      if(bounds.position_bounded_&&(candidate<bounds.min_position_||candidate>bounds.max_position_)) continue;
      if(std::abs(candidate-near)<std::abs(best-near)) best=candidate;
    }
    state.setVariablePosition(name,best);
  }
  state.update();
}

struct LaserSweepGeometryChoice { double standoff,tilt; };
inline std::vector<LaserSweepGeometryChoice> laserGeometryChoices(const LaserLineConfig& config) {
  std::vector<LaserSweepGeometryChoice> out{{config.standoff,0.}};
  // Preserve the normal, nominal 220 mm attempt first. Incidence uses the
  // existing measurement tolerance with a margin, never a free roll angle.
  for(double delta:{0.,-.5*config.standoff_search_radius,-config.standoff_search_radius,
                         .5*config.standoff_search_radius,config.standoff_search_radius}) {
    const double standoff=config.standoff+delta;
    if(standoff<.15||standoff>.25) continue;
    for(double tilt:{0.,-.99*config.axis_angle,.99*config.axis_angle}) {
      if(std::none_of(out.begin(),out.end(),[&](const auto& c){return std::abs(c.standoff-standoff)<1e-9&&std::abs(c.tilt-tilt)<1e-9;}))
        out.push_back({standoff,tilt});
    }
  }
  return out;
}

inline LaserSweepPlan planLaserSweep(moveit::planning_interface::MoveGroupInterface& move,
    const rclcpp::Logger& logger,const std::string& ik_link,const LaserLineGeometry& geometry,
    const moveit::core::RobotState& station_hint,const LaserLineConfig& config,
    const motion::TransitPlannerOptions& transit,const planning_scene::PlanningSceneConstPtr& nominal,
    const std::vector<LaserSweepSeed>& extra_seeds={},const LaserSweepObserver& observer={},
    const std::string& feature="",const LaserStationSearch* station_search=nullptr) {
  auto station=station_hint;
  const auto* group=station.getJointModelGroup(move.getName());
  const auto* sensor=station.getRobotModel()->getLinkModel(config.sensor_frame);
  const auto* ik=station.getRobotModel()->getLinkModel(ik_link);
  config.validate();
  if(!group||!sensor||!ik||!transit.scene||rigidAssembly(sensor)!=rigidAssembly(ik))
    throw std::runtime_error("laser_line requires a calibrated URDF sensor link rigidly attached to the camera IK assembly");
  if(!group->getSolverInstance()) throw std::runtime_error("laser_line IK solver absent for group="+move.getName());
  const Eigen::Isometry3d link_from_sensor=station.getGlobalLinkTransform(ik_link).inverse()*
      station.getGlobalLinkTransform(config.sensor_frame);
  RCLCPP_INFO(logger,"[KERF LASER AXES] frame=%s forward=+X line=+Z roll_about_X=fixed_per_sweep alternatives_deg=[0,180]; line perpendicular to kerf",
      config.sensor_frame.c_str());
  const auto stateFailure=[&](const moveit::core::RobotState& q) -> std::string {
    if(!q.satisfiesBounds(group)) return "joint_bounds";
    const auto collision=[&](const planning_scene::PlanningSceneConstPtr& scene,const char* label) {
      if(!scene) return std::string{};
      const auto feasibility=motion::stateFeasibilityFailure(scene,q);
      if(!feasibility.empty()) return std::string(label)+" "+feasibility;
      if(!scene->isStateColliding(q,move.getName())) return std::string{};
      collision_detection::CollisionRequest request;collision_detection::CollisionResult result;
      request.group_name=move.getName();request.contacts=true;request.max_contacts=3;request.max_contacts_per_pair=1;
      scene->checkCollision(request,result,q);
      std::ostringstream text;text<<label;
      for(const auto& pair:result.contacts) text<<' '<<pair.first.first<<'/'<<pair.first.second;
      return text.str();
    };
    auto why=collision(transit.scene,"corrected_scene_collision");
    return why.empty()?collision(nominal,"nominal_scene_collision"):why;
  };
  std::string validation_failure;
  const auto validatePlan=[&](const LaserPlan& plan) {
    validation_failure.clear();
    if(motion::maximumExcessJointTravel(plan.trajectory_)>2.0) {
      validation_failure="excess_joint_travel_over_2_rad";return false;
    }
    if(!transit.scene->isPathValid(plan.start_state_,plan.trajectory_,move.getName())) {
      validation_failure="corrected_scene_path";return false;
    }
    if(nominal&&!nominal->isPathValid(plan.start_state_,plan.trajectory_,move.getName())) {
      validation_failure="nominal_scene_path";return false;
    }
    robot_trajectory::RobotTrajectory trajectory(move.getRobotModel(),move.getName());
    trajectory.setRobotTrajectoryMsg(station,plan.start_state_,plan.trajectory_);
    if(trajectory.empty()) {validation_failure="empty_trajectory";return false;}
    for(size_t i=0;i<trajectory.getWayPointCount();++i) {
      const auto& q=trajectory.getWayPoint(i);
      if(laserJointDelta(q,station,group)>config.station_delta) {
        validation_failure="station_joint_delta waypoint="+std::to_string(i);return false;
      }
      const auto why=stateFailure(q);
      if(!why.empty()) {validation_failure=why+" waypoint="+std::to_string(i);return false;}
      if(i) {
        const auto& prev=trajectory.getWayPoint(i-1);
        const auto steps=std::max<size_t>(1,std::ceil(laserJointDelta(prev,q,group)/.01));
        for(size_t j=1;j<steps;++j) {
          auto between=prev;prev.interpolate(q,double(j)/steps,between);between.update();
          const auto why=stateFailure(between);
          if(!why.empty()) {validation_failure=why+" interpolation_after="+std::to_string(i-1);return false;}
        }
      }
    }
    return true;
  };
  std::vector<LaserSweepSeed> seeds{{"saved_station",station}};
  for(const auto& seed:extra_seeds) {
    if(seeds.size()>=4) break;
    if(seed.state.getRobotModel()!=station.getRobotModel()||!seed.state.satisfiesBounds(group)) continue;
    if(std::none_of(seeds.begin(),seeds.end(),[&](const auto& old){return laserJointDelta(old.state,seed.state,group)<1e-5;}))
      seeds.push_back(seed);
  }
  const auto offsets=laserSweepOffsets(config.in_plane_offset);
  for(const auto& seed:seeds) {
    std::ostringstream text;
    for(const auto& name:group->getVariableNames()) text<<name<<'='<<seed.state.getVariablePosition(name)<<' ';
    RCLCPP_INFO(logger,"[KERF LASER SEED] feature=%s name=%s joints_rad={%s}",feature.c_str(),seed.name.c_str(),text.str().c_str());
  }
  const auto steps=std::max<size_t>(1,std::ceil(geometry.length/config.step));
  if(steps>2000) throw std::runtime_error("Laser sweep exceeds waypoint budget");
  const auto choices=laserGeometryChoices(config);
  RCLCPP_INFO(logger,"[KERF LASER SEARCH] feature=%s standoff_mm=%.1f in_plane_radius_mm=%.1f seeds=%zu candidates_max=%zu ik_timeout_ms=%.1f step_mm=%.1f station_delta_rad=%.3f joint_step_rad=%.3f; full feature retained, no free roll",
      feature.c_str(),config.standoff*1000,config.in_plane_offset*1000,seeds.size(),choices.size()*2*seeds.size()*offsets.size(),
      config.ik_timeout*1000,config.step*1000,config.station_delta,config.joint_step);
  RCLCPP_INFO(logger,"[KERF LASER SEARCH BOUNDS] geometry_choices=%zu standoff_search_radius_mm=%.1f incidence_limit_deg=%.3f station_joint_limit_unchanged=%.3f",
      choices.size(),config.standoff_search_radius*1000,config.axis_angle*180/M_PI,config.station_delta);
  std::vector<std::string> failures;size_t candidate=0,furthest=0,validated_points_best=0;
  std::map<std::string,size_t> failure_counts;
  const auto solver=group->getSolverInstance();
  RCLCPP_INFO(logger,"[KERF LASER IK CONFIG] group=%s target_link=%s solver_base=%s solver_tip=%s per_call_budget_ms=%.1f; IK search failure is not proof of unreachability",
      move.getName().c_str(),ik_link.c_str(),solver->getBaseFrame().c_str(),solver->getTipFrame().c_str(),config.ik_timeout*1000);
  struct Candidate {size_t choice,seed;double offset,rank;bool flip;};
  std::vector<Candidate> ordered;
  // Breadth across distinct targets before changing seeds for the same target.
  // The undirected line has two valid rolls; prefer the one near each seed.
  for(size_t si=0;si<seeds.size();++si) {
    std::vector<Candidate> pass;
    const auto seed_pose=seeds[si].state.getGlobalLinkTransform(config.sensor_frame);
    for(size_t ci=0;ci<choices.size();++ci) for(double offset:offsets) for(bool flip:{false,true}) {
      const auto target=geometry.pose(0.,choices[ci].standoff,flip,offset,choices[ci].tilt);
      const double angle=Eigen::AngleAxisd(target.linear()*seed_pose.linear().transpose()).angle();
      pass.push_back({ci,si,offset,angle+2.*std::abs(offset)+std::abs(choices[ci].tilt)*.1,flip});
    }
    std::stable_sort(pass.begin(),pass.end(),[](const auto& a,const auto& b){return a.rank<b.rank;});
    ordered.insert(ordered.end(),pass.begin(),pass.end());
  }
  struct SolvedBranch {size_t choice;double offset;bool flip;moveit::core::RobotState first;};
  std::vector<SolvedBranch> tried_branches;
  for(const auto& candidate_spec:ordered) {
    station=station_hint;
    const auto& choice=choices[candidate_spec.choice];const auto& seed=seeds[candidate_spec.seed];
    const double offset=candidate_spec.offset;const bool flip=candidate_spec.flip;
    // A single parallel offset and fixed roll branch for the entire measured leg.
    const auto begun=std::chrono::steady_clock::now();
    LaserSweepDiagnostic d;d.candidate=candidate++;d.feature=feature;d.seed=seed.name;
    d.flip=flip;d.offset=offset;d.steps=steps;d.standoff=choice.standoff;d.incidence_tilt=choice.tilt;
    const auto wantedPose=[&](double s){return geometry.pose(s,choice.standoff,flip,offset,choice.tilt);};
    for(double s:{0.,.5,1.}) d.targets.push_back(wantedPose(s));
    d.target=d.targets.front();
    const auto emit=[&](bool rejected) {
      d.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begun).count();
      const auto text=laserSweepDiagnosticText(d);
      if(rejected) {
        ++failure_counts[d.predicate];furthest=std::max(furthest,d.waypoint);
        RCLCPP_WARN(logger,"[KERF LASER REJECT] %s",text.c_str());
        std::ostringstream compact;compact<<'#'<<d.candidate<<" roll="<<(d.flip?180:0)<<" offset_mm="<<d.offset*1000
            <<" seed="<<d.seed<<' '<<d.stage<<'/'<<d.predicate<<" waypoint="<<d.waypoint<<'/'<<d.steps;
        failures.push_back(compact.str());
      }
      else RCLCPP_INFO(logger,"[KERF LASER CANDIDATE] %s",text.c_str());
      if(observer) observer(d);
    };
    emit(false);
    try {
    motion::PlanningBudgetScope::check("laser sweep sampling");
    const auto inspect=[&](const moveit::core::RobotState& q,const moveit::core::RobotState& previous,
        const Eigen::Isometry3d& wanted) {
      d.target=wanted;d.actual=q.getGlobalLinkTransform(config.sensor_frame);d.has_actual=true;
      d.position_error=(d.actual.translation()-wanted.translation()).norm();
      d.normal_error=std::abs((d.actual.translation()-wanted.translation()).dot(geometry.outward));
      d.angle_error=Eigen::AngleAxisd(d.actual.linear()*wanted.linear().transpose()).angle();
      d.station_delta=0;d.step_delta=0;d.station_joint.clear();d.step_joint.clear();
      for(const auto& name:group->getVariableNames()) {
        const double a=std::abs(q.getVariablePosition(name)-station.getVariablePosition(name));
        const double b=std::abs(q.getVariablePosition(name)-previous.getVariablePosition(name));
        if(a>d.station_delta) {d.station_delta=a;d.station_joint=name;}
        if(b>d.step_delta) {d.step_delta=b;d.step_joint=name;}
      }
    };
    robot_trajectory::RobotTrajectory linear(move.getRobotModel(),move.getName());
    auto state=motion::stationaryState(seed.state);bool solved=true;double peak_station=0.,peak_step=0.;std::string peak_station_joint;
    for(size_t i=0;i<=steps;++i) {
      motion::PlanningBudgetScope::check("laser sweep IK");
      const auto previous=state;
      d.waypoint=i;d.s=double(i)/steps;d.stage="linear_ik";d.has_actual=false;
      const auto target=wantedPose(d.s);d.target=target;
      const Eigen::Isometry3d body=target*link_from_sensor.inverse();
      const double ik_budget=motion::PlanningBudgetScope::slice(config.ik_timeout,"laser sweep IK");
      const auto ik_begin=std::chrono::steady_clock::now();
      size_t rejected_branches=0,rejected_bounds=0,rejected_station=0,rejected_step=0,rejected_collision=0;
      std::string collision_reason;
      double rejected_delta=0.,rejected_step_delta=0.;std::string rejected_joint,rejected_step_joint;
      LaserIKClosestRejection closest;
      const moveit::core::GroupStateValidityCallbackFn near_branch=[&](moveit::core::RobotState* q,
          const moveit::core::JointModelGroup* g,const double* values) {
        q->setJointGroupPositions(g,values);laserNearestEquivalent(*q,previous,g);
        double station_delta=0.,step_delta=0.;std::string joint,step_joint;
        for(const auto& name:g->getVariableNames()) {
          const double delta=std::abs(q->getVariablePosition(name)-station.getVariablePosition(name));
          if(delta>station_delta) {station_delta=delta;joint=name;}
          const double step=std::abs(q->getVariablePosition(name)-previous.getVariablePosition(name));
          if(step>step_delta) {step_delta=step;step_joint=name;}
        }
        const bool bounds_ok=q->satisfiesBounds(g),station_ok=station_search||station_delta<=config.station_delta;
        const bool step_ok=!i||step_delta<=config.joint_step;
        rejected_bounds+=!bounds_ok;rejected_station+=!station_ok;rejected_step+=!step_ok;
        std::string collision;
        if(bounds_ok&&station_ok&&step_ok) collision=stateFailure(*q);
        if(!collision.empty()) {++rejected_collision;collision_reason=collision;}
        const bool acceptable=bounds_ok&&station_ok&&step_ok&&collision.empty();
        if(!acceptable) {
          ++rejected_branches;
          if(collision.empty()) closest.consider(bounds_ok,station_delta,step_delta,joint,step_joint,config.station_delta,config.joint_step,i>0);
          if(station_delta>rejected_delta){rejected_delta=station_delta;rejected_joint=joint;}
          if(!step_ok&&step_delta>rejected_step_delta){rejected_step_delta=step_delta;rejected_step_joint=step_joint;}
        }
        return acceptable;
      };
      if(!state.setFromIK(group,body,ik_link,ik_budget,near_branch)) {
        const auto seed_pose=previous.getGlobalLinkTransform(config.sensor_frame);
        std::ostringstream detail;
        detail<<(rejected_branches?"IK returned solutions, but all violated configured constraints. ":"IK returned no solution within the search budget. ")
              <<"Search failure is not proof of unreachability. budget_ms="<<ik_budget*1000
              <<" elapsed_ms="<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-ik_begin).count()
              <<" seed_to_target_mm="<<(seed_pose.translation()-target.translation()).norm()*1000
              <<" seed_to_target_deg="<<Eigen::AngleAxisd(target.linear()*seed_pose.linear().transpose()).angle()*180/M_PI
              <<" collision_rejections="<<rejected_collision<<" collision_detail='"<<collision_reason<<"' rejected_joint_branches="<<rejected_branches
              <<" joint_bounds_rejections="<<rejected_bounds<<" station_travel_rejections="<<rejected_station
              <<" adjacent_step_rejections="<<rejected_step;
        if(closest.present) detail<<" closest_station_delta_rad="<<closest.station_delta<<" closest_station_joint="<<closest.station_joint
              <<" station_excess_rad="<<std::max(0.,closest.station_delta-config.station_delta)
              <<" closest_adjacent_delta_rad="<<closest.step_delta<<" closest_adjacent_joint="<<closest.step_joint
              <<" adjacent_excess_rad="<<(i?std::max(0.,closest.step_delta-config.joint_step):0.)
              <<" closest_bounds_ok="<<closest.bounds_ok;
        if(rejected_branches) detail<<" largest_station_delta_rad="<<rejected_delta<<" joint="<<rejected_joint
              <<" station_limit_rad="<<config.station_delta<<" adjacent_limit_rad="<<config.joint_step;
        if(rejected_step) detail<<" largest_adjacent_delta_rad="<<rejected_step_delta<<" adjacent_joint="<<rejected_step_joint;
        d.detail=detail.str();d.predicate=rejected_branches?"ik_joint_branch_rejected":"ik_search_no_solution";
        if(rejected_collision&&!rejected_bounds&&!rejected_station&&!rejected_step) d.predicate="ik_collision_branch_rejected";
        if(closest.present&&closest.bounds_ok&&closest.station_delta>config.station_delta&&(!i||closest.step_delta<=config.joint_step))
          d.predicate="station_allowance_exceeded";
        else if(closest.present&&closest.bounds_ok&&closest.station_delta<=config.station_delta&&i&&closest.step_delta>config.joint_step)
          d.predicate="adjacent_joint_step_exceeded";
        solved=false;break;
      }
      laserNearestEquivalent(state,previous,group);
      inspect(state,previous,target);d.stage="waypoint_validation";d.predicate.clear();d.detail.clear();
      if(d.position_error>.0005) d.predicate="position_error";
      else if(d.angle_error>.005) d.predicate="orientation_error";
      else if(!station_search&&d.station_delta>config.station_delta) d.predicate="station_joint_delta";
      else if(i&&d.step_delta>config.joint_step) d.predicate="adjacent_joint_delta";
      else if(!(d.detail=stateFailure(state)).empty()) d.predicate=d.detail.substr(0,d.detail.find(' '));
      if(!d.predicate.empty()) {
        if(d.predicate=="station_joint_delta") d.detail="IK solved, but joint="+d.station_joint+" delta_rad="+
            std::to_string(d.station_delta)+" exceeds station_limit_rad="+std::to_string(config.station_delta)+"; joint travel rejected before collision checking";
        else if(d.predicate=="adjacent_joint_delta") d.detail="IK solved, but joint="+d.step_joint+" step_rad="+
            std::to_string(d.step_delta)+" exceeds adjacent_limit_rad="+std::to_string(config.joint_step);
        solved=false;break;
      }
      if(i==0 && std::any_of(tried_branches.begin(),tried_branches.end(),[&](const auto& old) {
          return old.choice==candidate_spec.choice&&old.offset==offset&&old.flip==flip&&laserJointDelta(old.first,state,group)<1e-4;
      })) {d.predicate="duplicate_solved_sweep_branch";d.detail="This full sweep branch already reached station/transit evaluation; trying a distinct target or IK branch";solved=false;break;}
      if(i) {
        // Joint interpolation between Cartesian samples must also remain on the line.
        const auto n=std::max<size_t>(2,std::ceil(laserJointDelta(previous,state,group)/.01));
        for(size_t k=1;k<n;++k) {
          auto mid=previous;previous.interpolate(state,double(k)/n,mid);mid.update();
          d.s=(i-1+double(k)/n)/steps;d.stage="linear_interpolation";
          const auto wanted=wantedPose(d.s);inspect(mid,previous,wanted);
          d.detail=stateFailure(mid);
          if(!d.detail.empty()) d.predicate=d.detail.substr(0,d.detail.find(' '));
          else if(d.position_error>.001) d.predicate="interpolated_position_error";
          else if(d.angle_error>.01) d.predicate="interpolated_orientation_error";
          else if(!station_search&&d.station_delta>config.station_delta) d.predicate="interpolated_station_joint_delta";
          if(!d.predicate.empty()) {solved=false;break;}
        }
        if(!solved) break;
      }
      inspect(state,previous,target);d.s=double(i)/steps;
      linear.addSuffixWayPoint(state,0.);
      validated_points_best=std::max(validated_points_best,i+1);
      if(d.station_delta>peak_station) {peak_station=d.station_delta;peak_station_joint=d.station_joint;}
      if(i) peak_step=std::max(peak_step,laserJointDelta(previous,state,group));
      furthest=std::max(furthest,i);
    }
    if(!solved) {emit(true);continue;}
    tried_branches.push_back({candidate_spec.choice,offset,flip,linear.getFirstWayPoint()});
    RCLCPP_INFO(logger,"[KERF LASER IK COMPLETE] feature=%s candidate=%zu validated_points=%zu/%zu max_station_delta_rad=%.6f joint=%s station_limit_rad=%.6f margin_rad=%.6f max_adjacent_step_rad=%.6f adjacent_limit_rad=%.6f station_check=%s; transit_and_final_validation_pending=1",
        feature.c_str(),d.candidate,linear.getWayPointCount(),steps+1,peak_station,peak_station_joint.c_str(),config.station_delta,config.station_delta-peak_station,peak_step,config.joint_step,
        station_search?"deferred_until_camera_selection":"passed");
    d.stage="time_parameterization";
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if(!timing.computeTimeStamps(linear,transit.velocity_scaling,transit.acceleration_scaling)) {
      d.predicate="time_parameterization_failed";emit(true);continue;
    }
    LaserPlan scan;moveit::core::robotStateToRobotStateMsg(linear.getFirstWayPoint(),scan.start_state_);
    linear.getRobotTrajectoryMsg(scan.trajectory_);
    // Stretch only: retain joint velocity/acceleration limits and cap sensor speed.
    double stretch=1.;
    for(size_t i=1;i<linear.getWayPointCount();++i) {
      const double dt=linear.getWayPointDurationFromPrevious(i);
      const double ds=(linear.getWayPoint(i).getGlobalLinkTransform(config.sensor_frame).translation()-
          linear.getWayPoint(i-1).getGlobalLinkTransform(config.sensor_frame).translation()).norm();
      if(dt<=0.) throw std::runtime_error("Laser sweep has nonpositive time step");
      stretch=std::max(stretch,ds/(dt*config.speed));
      // Bound instantaneous sensor speed from the sampled joint velocities too.
      Eigen::MatrixXd jacobian;
      if(linear.getWayPoint(i).getJacobian(group,sensor,Eigen::Vector3d::Zero(),jacobian)) {
        std::vector<double> velocities;linear.getWayPoint(i).copyJointGroupVelocities(group,velocities);
        const Eigen::Map<const Eigen::VectorXd> v(velocities.data(),velocities.size());
        stretch=std::max(stretch,(jacobian.topRows(3)*v).norm()/config.speed);
      }
    }
    stretch*=1.01;
    for(auto& point:scan.trajectory_.joint_trajectory.points) {
      point.time_from_start=rclcpp::Duration::from_seconds(rclcpp::Duration(point.time_from_start).seconds()*stretch);
      for(auto& v:point.velocities) v/=stretch;
      for(auto& a:point.accelerations) a/=(stretch*stretch);
    }
    const double duration=rclcpp::Duration(scan.trajectory_.joint_trajectory.points.back().time_from_start).seconds();
    if(duration>config.max_duration) {d.predicate="sweep_duration_limit";d.detail="duration_s="+std::to_string(duration);emit(true);continue;}
    const auto camera_stations=station_search?station_search->candidates(linear):std::vector<moveit::core::RobotState>{station};
    if(camera_stations.empty()) {d.stage="camera_from_laser";d.predicate="no_framed_camera_station";emit(true);continue;}
    for(const auto& camera_station:camera_stations) {
    station=motion::stationaryState(camera_station);
    if(!validatePlan(scan)) {d.stage="camera_sweep_joint_allowance";d.predicate="station_allowance_or_scan_collision";d.detail=validation_failure;emit(true);continue;}
    auto options=transit;options.home_joints.clear();
    options.validate=[&](const auto& p){
      if(transit.validate&&!transit.validate(p)) {validation_failure="transit_travel_bound";return false;}
      return validatePlan(p);
    };
    d.stage="station_to_laser_start";d.waypoint=0;d.s=0.;d.target=d.targets.front();d.has_actual=false;validation_failure.clear();
    auto entry=motion::planTransit(move,logger,station,linear.getFirstWayPoint(),options);
    if(!entry) {d.predicate="transit_no_plan";d.detail=validation_failure;emit(true);continue;}
    d.stage="laser_end_to_station";d.waypoint=steps;d.s=1.;d.target=d.targets.back();validation_failure.clear();
    auto exit=motion::planTransit(move,logger,linear.getLastWayPoint(),station,options);
    if(!exit) {d.predicate="transit_no_plan";d.detail=validation_failure;emit(true);continue;}
    d.stage="final_validation";
    if(!validatePlan(*entry)||!validatePlan(scan)||!validatePlan(*exit)) {
      d.predicate="path_validation";d.detail=validation_failure;emit(true);continue;
    }
    const LaserSweepPlan result{geometry,{*entry,scan,*exit},offset,choice.standoff};
    if(station_search&&!station_search->accept(result,station)) {
      d.stage="camera_cut_connectors";d.predicate="cut_station_route_rejected";emit(true);continue;
    }
    d.predicate="accepted";d.detail.clear();
    for(size_t i=0;i<linear.getWayPointCount();++i)
      if(i==0||i+1==linear.getWayPointCount()||i%std::max<size_t>(1,linear.getWayPointCount()/64)==0)
        d.solved_path.push_back(linear.getWayPoint(i).getGlobalLinkTransform(config.sensor_frame));
    emit(false);
    RCLCPP_INFO(logger,"[KERF LASER PLAN] length_mm=%.1f standoff_mm=%.1f speed_mm_s=%.2f duration_s=%.2f points=%zu flip=%d roll_deg=%d forward=+X line=+Z; station round trip included",
        geometry.length*1000,choice.standoff*1000,config.speed*1000,duration,linear.getWayPointCount(),int(flip),flip?180:0);
    return result;
    }
    } catch(const motion::PlanningInterrupted& stopped) {
      d.predicate=stopped.reason==motion::PlanningInterrupted::Reason::Canceled?"planning_canceled":"planning_deadline";
      d.detail=stopped.what();emit(true);throw;
    }
  }
  std::ostringstream summary;summary<<"No acceptable full laser sweep: candidates="<<failures.size()
      <<" furthest_waypoint="<<furthest<<'/'<<steps<<" nominal_standoff_mm="<<config.standoff*1000
              <<" validated_waypoints_best="<<validated_points_best<<'/'<<(steps+1)<<" (furthest_waypoint may be a rejected target)"
      <<" standoff_search_mm="<<config.standoff_search_radius*1000<<" incidence_limit_deg="<<config.axis_angle*180/M_PI
      <<"; rejections={";
  for(const auto& item:failure_counts) summary<<item.first<<':'<<item.second<<' ';
  summary<<"}; IK search failures do not establish unreachability. Candidate poses and exact predicates are in KERF LASER REJECT logs and laser_planning_markers.";
  throw std::runtime_error(summary.str());
}

// This context carries only small scalar messages; never share the cloud/action
// executor or do TF waits, serialization, or MoveIt calls inside its callback.
class LaserLineReceiver {
public:
  using Message=hb_robot_baumer::msg::BaumerMeasurement;
  using Clock=std::chrono::steady_clock;
  LaserLineReceiver(rclcpp::Node& owner,const LaserLineConfig& config):config_(config),receiver_(owner,"_laser") {
    subscription_=receiver_.node().create_subscription<Message>(config.topic,rclcpp::QoS(10).best_effort(),
        [this](Message::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);last_=msg;received_=Clock::now();
          if(!active_) return;
          if(samples_.size()==15000) {++dropped_;return;}
          samples_.push_back(*msg);
        });
    receiver_.start();
  }
  ~LaserLineReceiver(){receiver_.stop();}
  bool ready(const rclcpp::Time& now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!last_||last_->header.stamp.sec<0||last_->header.stamp.nanosec>=1000000000u) return false;
    const double age=(now-rclcpp::Time(last_->header.stamp,now.get_clock_type())).seconds();
    return age>=-.005&&age<1.&&Clock::now()-received_<std::chrono::seconds(1)&&
        last_->measurement_type==6&&last_->measurement_name=="gap_width"&&last_->header.frame_id==config_.sensor_frame;
  }
  void begin(){std::lock_guard<std::mutex> lock(mutex_);samples_.clear();dropped_=0;active_=true;}
  void stop(){std::lock_guard<std::mutex> lock(mutex_);active_=false;}
  std::pair<std::vector<Message>,uint32_t> take() {
    std::lock_guard<std::mutex> lock(mutex_);active_=false;
    std::vector<Message> data;data.swap(samples_);return {std::move(data),dropped_};
  }
private:
  LaserLineConfig config_;
  std::mutex mutex_;
  Message::ConstSharedPtr last_;
  Clock::time_point received_{};
  bool active_=false;uint32_t dropped_=0;
  std::vector<Message> samples_;
  IsolatedCallbackNode receiver_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
};
} // namespace hb_robot_skills
