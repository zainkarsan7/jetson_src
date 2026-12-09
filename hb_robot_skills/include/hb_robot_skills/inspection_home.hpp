#pragma once

#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace hb_robot_skills {
// Startup setting shared by every skill using the SRDF inspection checkpoint.
inline std::string inspectionHomeParameter(rclcpp::Node& node) {
  if (!node.has_parameter("inspection_home_state"))
    node.declare_parameter<std::string>("inspection_home_state", "inspection_home");
  const auto name = node.get_parameter("inspection_home_state").as_string();
  if (name.empty()) throw std::invalid_argument("inspection_home_state must not be empty");
  RCLCPP_INFO(node.get_logger(), "[HOME CONFIG] inspection_home_state=%s (startup setting)", name.c_str());
  return name;
}

inline void validateInspectionHome(const moveit::core::RobotModelConstPtr& model,
                                  const std::string& group, const std::string& name) {
  const auto* joints = model->getJointModelGroup(group);
  if (!joints) throw std::invalid_argument("Unknown inspection home planning group: " + group);
  const auto& names = joints->getDefaultStateNames();
  if (std::find(names.begin(), names.end(), name) == names.end())
    throw std::invalid_argument("inspection_home_state='" + name + "' is missing from SRDF group '" + group + "'");
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  if (!state.setToDefaultValues(joints, name) || !state.satisfiesBounds(joints))
    throw std::invalid_argument("inspection_home_state='" + name + "' violates joint bounds");
}
}  // namespace hb_robot_skills
