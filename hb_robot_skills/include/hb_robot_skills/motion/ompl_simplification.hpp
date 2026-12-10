#pragma once
#include "hb_robot_skills/motion/transit_planner.hpp"
namespace hb_robot_skills::motion {
// Same scene/ACM, unwrapped joints, fixed endpoints. Returns the original unless
// a fully revalidated and retimed path lowers the transit joint-travel cost.
MoveGroup::Plan simplifyOmplTransit(const MoveGroup::Plan&,const std::string& group,
    const TransitPlannerOptions&,const rclcpp::Logger&);
}
