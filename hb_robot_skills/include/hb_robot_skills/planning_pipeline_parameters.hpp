#pragma once
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>

namespace hb_robot_skills {
inline std::string declarePlanningPipeline(rclcpp::Node& node, const std::string& pipeline) {
  if (pipeline.empty()) throw std::invalid_argument("Private planning pipeline ID is empty");
  const auto prefix = pipeline + ".";
  // InspectCut deliberately declares its application parameters explicitly.
  // Launch overrides for plugin namespaces therefore also need declaring
  // before PlanningPipeline queries them; otherwise MoveIt picks a fallback.
  const auto overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto& entry : overrides)
    if (entry.first.compare(0, prefix.size(), prefix) == 0 && !node.has_parameter(entry.first))
      node.declare_parameter(entry.first, entry.second);
  std::string plugin;
  if (!node.has_parameter(prefix + "planning_plugin") ||
      !node.get_parameter(prefix + "planning_plugin", plugin) || plugin.empty())
    throw std::runtime_error("Missing " + prefix + "planning_plugin; refusing arbitrary planner fallback");
  return plugin;
}
} // namespace hb_robot_skills
