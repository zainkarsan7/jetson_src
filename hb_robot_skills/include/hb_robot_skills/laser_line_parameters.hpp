#pragma once
#include "hb_robot_skills/laser_line_evidence.hpp"
#include <rclcpp/rclcpp.hpp>
namespace hb_robot_skills {
inline LaserLineConfig laserPlanningParameters(rclcpp::Node& node) {
  LaserLineConfig c;
  const auto value=[&](const std::string& key,double fallback) {
    if(!node.has_parameter(key)) node.declare_parameter<double>(key,fallback);
    return node.get_parameter(key).as_double();
  };
  if(!node.has_parameter("laser_line.sensor_frame")) node.declare_parameter<std::string>("laser_line.sensor_frame",c.sensor_frame);
  c.sensor_frame=node.get_parameter("laser_line.sensor_frame").as_string();
  c.standoff=value("laser_line.standoff_m",c.standoff);
  c.standoff_search_radius=value("laser_line.standoff_search_radius_m",c.standoff_search_radius);
  c.speed=value("laser_line.speed_m_s",c.speed);
  c.transit_velocity=value("laser_line.transit_velocity_scaling",c.transit_velocity);
  c.transit_acceleration=value("laser_line.transit_acceleration_scaling",c.transit_acceleration);
  c.step=value("laser_line.cartesian_step_m",c.step);
  c.joint_step=value("laser_line.max_joint_step_rad",c.joint_step);
  c.station_delta=value("laser_line.max_station_joint_delta_rad",c.station_delta);
  c.in_plane_offset=value("laser_line.in_plane_search_radius_m",c.in_plane_offset);
  c.ik_timeout=value("laser_line.ik_timeout_s",c.ik_timeout);
  c.axis_angle=value("laser_line.max_axis_angle_rad",c.axis_angle);
  c.max_duration=value("laser_line.max_sweep_duration_s",c.max_duration);
  c.validate();return c;
}
} // namespace hb_robot_skills
