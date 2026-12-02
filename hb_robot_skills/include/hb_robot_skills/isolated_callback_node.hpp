#pragma once
#include <hb_robot_interfaces/isolated_callback_node.hpp>

// Retain the existing skills API; BT and skills now use the same receiver.
namespace hb_robot_skills {
using IsolatedCallbackNode = hb_robot::IsolatedCallbackNode;
} // namespace hb_robot_skills
