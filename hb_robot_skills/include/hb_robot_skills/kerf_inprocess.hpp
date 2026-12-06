#pragma once
#include <hb_robot_interfaces/msg/kerf_identification.hpp>
#include <hb_robot_interfaces/msg/kerf_observation.hpp>
#include <hb_robot_interfaces/msg/kerf_laser_profile.hpp>
#include <hb_robot_interfaces/msg/kerf_process_history.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <vector>

namespace hb_robot_skills {
// The action worker is the sole inference caller. Only history reception uses a
// separate callback; that callback stores small messages and never runs Python.
class KerfInProcess {
 public:
  using Result = hb_robot_interfaces::msg::KerfIdentification;
  explicit KerfInProcess(rclcpp::Node& node);
  ~KerfInProcess();
  void history(hb_robot_interfaces::msg::KerfProcessHistory::ConstSharedPtr message);
  Result observe(const hb_robot_interfaces::msg::KerfObservation& observation);
  std::vector<Result> laser(const hb_robot_interfaces::msg::KerfLaserProfile& profile);
  std::vector<Result> refresh();
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
