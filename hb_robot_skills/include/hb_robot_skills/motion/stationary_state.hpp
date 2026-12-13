#pragma once

#include <moveit/robot_state/robot_state.h>

namespace hb_robot_skills::motion {

// A pose used as a stationary planning boundary is not a sample of ongoing
// motion. In particular, a timed laser midpoint carries nonzero scan velocity.
// Copy all kinematics (including unwrapped joints and attached bodies), but do
// not carry those derivatives/efforts into PTP or stopped-route retiming.
// This does NOT establish that the physical robot has stopped; execution must
// still pass the existing measured-state, stationary and approval checks.
inline moveit::core::RobotState stationaryState(const moveit::core::RobotState& source) {
  auto result=source;
  result.dropDynamics();
  result.zeroVelocities();
  result.zeroAccelerations();
  return result;
}

} // namespace hb_robot_skills::motion
