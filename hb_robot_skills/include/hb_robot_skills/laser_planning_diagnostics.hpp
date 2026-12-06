#pragma once
#include "hb_robot_skills/laser_line_evidence.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <functional>
#include <iomanip>
#include <sstream>

namespace hb_robot_skills {
inline std::vector<double> laserSweepOffsets(double radius) {
  if(!std::isfinite(radius)||radius<0.||radius>.02)
    throw std::invalid_argument("Invalid laser in-plane offset radius");
  return radius==0. ? std::vector<double>{0.} : std::vector<double>{0.,radius*.5,-radius*.5,radius,-radius};
}

struct LaserSweepDiagnostic {
  size_t candidate=0,waypoint=0,steps=0;
  std::string feature,seed,stage="sampling",predicate="pending",detail;
  bool flip=false,has_actual=false;
  double offset=0.,s=0.,elapsed_ms=0.,standoff=0.,incidence_tilt=0.;
  double position_error=0.,normal_error=0.,angle_error=0.,station_delta=0.,step_delta=0.;
  std::string station_joint,step_joint;
  Eigen::Isometry3d target=Eigen::Isometry3d::Identity(),actual=Eigen::Isometry3d::Identity();
  std::vector<Eigen::Isometry3d> targets,solved_path;
};
using LaserSweepObserver=std::function<void(const LaserSweepDiagnostic&)>;

inline std::string laserSweepDiagnosticText(const LaserSweepDiagnostic& d) {
  const Eigen::Quaterniond orientation(d.target.linear());
  std::ostringstream out;out<<std::setprecision(6)
      <<"feature="<<d.feature<<" candidate="<<d.candidate<<" roll_deg="<<(d.flip?180:0)
      <<" in_plane_offset_mm="<<d.offset*1000<<" standoff_mm="<<d.standoff*1000
      <<" incidence_deg="<<d.incidence_tilt*180/M_PI<<" seed="<<d.seed<<" stage="<<d.stage
      <<" predicate="<<d.predicate<<" waypoint="<<d.waypoint<<'/'<<d.steps<<" s="<<d.s
      <<" target_xyz_m=["<<d.target.translation().transpose()<<"] target_q_xyzw=["<<orientation.coeffs().transpose()
      <<"] elapsed_ms="<<d.elapsed_ms;
  if(d.has_actual) out<<" position_error_mm="<<d.position_error*1000
      <<" normal_error_mm="<<d.normal_error*1000<<" angle_error_deg="<<d.angle_error*180/M_PI
      <<" station_dq_rad="<<d.station_delta<<" station_joint="<<d.station_joint
      <<" step_dq_rad="<<d.step_delta<<" step_joint="<<d.step_joint;
  if(!d.detail.empty()) out<<" detail='"<<d.detail<<"'";
  return out.str();
}

// A bounded, latched snapshot: proposed poses, exact failed target, and the
// selected sensor path. No camera/cloud traffic and no robot commands.
inline visualization_msgs::msg::MarkerArray laserSweepMarkers(
    const std::vector<LaserSweepDiagnostic>& attempts,const std::string& frame,
    const builtin_interfaces::msg::Time& stamp) {
  using Marker=visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  Marker clear;clear.action=Marker::DELETEALL;out.markers.push_back(clear);
  const auto point=[](const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point v;v.x=p.x();v.y=p.y();v.z=p.z();return v;
  };
  for(const auto& d:attempts) {
    const bool accepted=d.predicate=="accepted",pending=d.predicate=="pending";
    const auto make=[&](const char* name,int type) {
      Marker m;m.header.frame_id=frame;m.header.stamp=stamp;
      m.ns=std::string("laser/")+d.feature+"/"+name;m.id=static_cast<int>(d.candidate);
      m.type=type;m.action=Marker::ADD;m.pose.orientation.w=1.;
      m.color.a=.85;m.color.r=accepted?.1:1.;m.color.g=accepted?1.:pending?.65:.15;m.color.b=.1;
      return m;
    };
    auto path=make("targets",Marker::LINE_STRIP);path.scale.x=.0015;
    for(const auto& pose:d.targets) path.points.push_back(point(pose.translation()));
    out.markers.push_back(path);
    auto axes=make("axes",Marker::LINE_LIST);axes.scale.x=.001;
    for(const auto& pose:d.targets) for(int axis=0;axis<3;++axis) {
      std_msgs::msg::ColorRGBA color;color.a=.65;color.r=axis==0;color.g=axis==1;color.b=axis==2;
      axes.points.push_back(point(pose.translation()));axes.colors.push_back(color);
      axes.points.push_back(point(pose.translation()+.025*pose.linear().col(axis)));axes.colors.push_back(color);
    }
    out.markers.push_back(axes);
    auto label=make("status",Marker::TEXT_VIEW_FACING);label.scale.z=.008;
    label.pose.position=point(d.targets.empty()?d.target.translation():d.targets.front().translation());
    label.pose.position.z+=.012;
    std::ostringstream text;text<<'#'<<d.candidate<<' '<<d.seed<<" roll="<<(d.flip?180:0)
        <<" offset="<<d.offset*1000<<"mm\n"<<d.stage<<'/'<<d.predicate<<" @"<<d.waypoint<<'/'<<d.steps;
    label.text=text.str();out.markers.push_back(label);
    if(!pending&&!accepted) {
      auto failed=make("failed_waypoint",Marker::SPHERE);failed.scale.x=failed.scale.y=failed.scale.z=.006;
      failed.pose.position=point(d.target.translation());out.markers.push_back(failed);
    }
    if(accepted) {
      auto solved=make("solved_sensor_path",Marker::LINE_STRIP);solved.scale.x=.003;
      for(const auto& pose:d.solved_path) solved.points.push_back(point(pose.translation()));
      out.markers.push_back(solved);
    }
  }
  return out;
}
} // namespace hb_robot_skills
