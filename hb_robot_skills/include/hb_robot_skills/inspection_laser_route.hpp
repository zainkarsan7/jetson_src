#pragma once
#include "hb_robot_skills/laser_line_inspection.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include <hb_robot_interfaces/msg/inspection_laser_route.hpp>
#include <iomanip>
#include <moveit/robot_state/conversions.h>

namespace hb_robot_skills {
// Includes the mount and world geometry: a route for a nominal/older correction
// cannot silently become the route for the current localized feature.
inline std::string laserRouteSignature(const LaserLineGeometry& g,const LaserLineConfig& c,
    const Eigen::Isometry3d& link_from_sensor) {
  std::ostringstream out;out<<std::fixed<<std::setprecision(6)<<c.sensor_frame;
  for(const auto* v:{&g.start,&g.end,&g.outward}) for(int i=0;i<3;++i) out<<' '<<(*v)[i];
  for(int i=0;i<4;++i) for(int j=0;j<4;++j) out<<' '<<link_from_sensor.matrix()(i,j);
  for(double v:{c.standoff,c.speed,c.step,c.joint_step,c.station_delta,c.in_plane_offset,
      c.standoff_search_radius,c.axis_angle,c.max_duration,c.transit_velocity,c.transit_acceleration}) out<<' '<<v;
  return out.str();
}

inline hb_robot_interfaces::msg::InspectionLaserRoute laserRouteMessage(
    const LaserSweepPlan& plan,const LaserLineConfig& config,const Eigen::Isometry3d& mount,
    const moveit::core::RobotState& station,const std::string& group,
    const std::string& context,const std::string& feature,const std_msgs::msg::Header& header) {
  hb_robot_interfaces::msg::InspectionLaserRoute msg;msg.header=header;
  msg.context_id=context;msg.feature_id=feature;msg.planning_signature=laserRouteSignature(plan.geometry,config,mount);
  msg.station.name=station.getJointModelGroup(group)->getVariableNames();station.copyJointGroupPositions(group,msg.station.position);
  for(const auto& leg:plan.legs) {msg.starts.push_back(leg.start_state_);msg.legs.push_back(leg.trajectory_);}
  msg.cross_track_offset_m=plan.cross_track_offset;msg.standoff_m=plan.standoff;return msg;
}

inline std::optional<LaserSweepPlan> reuseLaserRoute(
    const hb_robot_interfaces::msg::InspectionLaserRoute& msg,const std::string& context,
    const std::string& feature,const std::string& frame,const LaserLineGeometry& geometry,
    const LaserLineConfig& config,const Eigen::Isometry3d& mount,
    const moveit::core::RobotState& station,const std::string& group,
    const planning_scene::PlanningSceneConstPtr& scene,const planning_scene::PlanningSceneConstPtr& nominal,
    std::string& reason) {
  const auto reject=[&](const std::string& why)->std::optional<LaserSweepPlan>{reason=why;return {};};
  const auto* jmg=station.getJointModelGroup(group);
  if(!jmg||msg.context_id!=context||msg.feature_id!=feature||msg.header.frame_id!=frame||
      msg.planning_signature!=laserRouteSignature(geometry,config,mount)) return reject("context_geometry_mount_or_settings_changed");
  if(msg.legs.size()!=3||msg.starts.size()!=3||msg.station.name.size()!=jmg->getVariableCount()||
     msg.station.position.size()!=msg.station.name.size()) return reject("cached_route_layout");
  for(const auto& name:jmg->getVariableNames()) {
    if(std::count(msg.station.name.begin(),msg.station.name.end(),name)!=1) return reject("cached_station_joints");
    const auto i=std::find(msg.station.name.begin(),msg.station.name.end(),name)-msg.station.name.begin();
    if(!std::isfinite(msg.station.position[i])||std::abs(msg.station.position[i]-station.getVariablePosition(name))>1e-4)
      return reject("cached_station_changed");
  }
  if(!std::isfinite(msg.cross_track_offset_m)||std::abs(msg.cross_track_offset_m)>config.in_plane_offset+1e-9||
     !std::isfinite(msg.standoff_m)||std::abs(msg.standoff_m-config.standoff)>config.standoff_search_radius+1e-9)
    return reject("cached_geometry_choice");
  auto previous=station;
  const auto same=[&](const auto& a,const auto& b){return laserJointDelta(a,b,jmg)<=1e-3;};
  std::vector<LaserPlan> legs;
  for(size_t leg=0;leg<3;++leg) {
    motion::PlanningBudgetScope::check("retained laser route validation");
    const auto& path=msg.legs[leg];std::string collision;
    if(!motion::checkedJointPath(path,scene,group,collision,.01) ||
       (nominal&&!motion::checkedJointPath(path,nominal,group,collision,.01))) return reject("cached_"+collision);
    if(motion::maximumExcessJointTravel(path)>2.0) return reject("cached_excess_joint_travel");
    const auto& t=path.joint_trajectory;
    if(leg==1&&t.points.size()<2) return reject("cached_short_scan");
    auto supplied_start=previous;
    moveit::core::robotStateMsgToRobotState(msg.starts[leg],supplied_start);supplied_start.update();
    if(!same(supplied_start,previous)) return reject("cached_start_metadata");
    auto state=previous;double last_time=-1.;
    Eigen::Matrix3d scan_rotation=Eigen::Matrix3d::Identity();double last_along=-1.;
    for(size_t i=0;i<t.points.size();++i) {
      const auto old=state;state.setVariablePositions(t.joint_names,t.points[i].positions);state.update();
      const double time=rclcpp::Duration(t.points[i].time_from_start).seconds();
      if(time<0||time<=last_time) return reject("cached_timing");last_time=time;
      for(const auto* values:{&t.points[i].velocities,&t.points[i].accelerations}) {
        if(!values->empty()&&values->size()!=t.joint_names.size()) return reject("cached_derivative_layout");
        for(double value:*values) if(!std::isfinite(value)) return reject("cached_nonfinite_derivative");
      }
      if(i==0||i+1==t.points.size()) for(double velocity:t.points[i].velocities)
        if(std::abs(velocity)>1e-4) return reject("cached_endpoint_not_stopped");
      if(i==0&&!same(state,previous)) return reject("cached_route_discontinuous");
      if(laserJointDelta(state,station,jmg)>config.station_delta) return reject("cached_station_allowance");
      if(leg==1) {
        if(i&&laserJointDelta(state,old,jmg)>config.joint_step) return reject("cached_adjacent_step");
        const Eigen::Isometry3d pose=state.getGlobalLinkTransform(config.sensor_frame);
        const auto ray=pose.linear().col(0);const double incidence=-ray.dot(geometry.outward);
        const double standoff=(pose.translation()-geometry.start).dot(geometry.outward);
        if(incidence<std::cos(config.axis_angle)||std::abs(standoff-msg.standoff_m)>.001||
           std::abs(pose.linear().col(2).dot(geometry.line_axis))<std::cos(config.axis_angle)) return reject("cached_laser_axis_or_standoff");
        const Eigen::Vector3d hit=pose.translation()+ray*standoff/incidence;
        const Eigen::Vector3d delta=hit-geometry.start-msg.cross_track_offset_m*geometry.line_axis;
        const double along=delta.dot(geometry.tangent);
        if((delta-along*geometry.tangent).norm()>.001||along<-.001||along>geometry.length+.001||
           (i&&along<last_along-.001)) return reject("cached_laser_line");
        if((i==0&&std::abs(along)>.001)||(i+1==t.points.size()&&std::abs(along-geometry.length)>.001))
          return reject("cached_laser_endpoints");
        if(i==0) scan_rotation=pose.linear();
        else if(Eigen::AngleAxisd(pose.linear()*scan_rotation.transpose()).angle()>.01) return reject("cached_laser_roll_changed");
        last_along=along;
      }
    }
    if(leg==1&&(last_time>config.max_duration||last_time+1e-3<geometry.length/config.speed))
      return reject("cached_sweep_duration");
    LaserPlan plan;moveit::core::robotStateToRobotStateMsg(previous,plan.start_state_);
    plan.trajectory_=path;legs.push_back(std::move(plan));previous=state;
  }
  if(!same(previous,station)) return reject("cached_round_trip_endpoint");
  reason="retained_pre_cut_route_valid";return LaserSweepPlan{geometry,std::move(legs),msg.cross_track_offset_m,msg.standoff_m};
}
} // namespace hb_robot_skills
