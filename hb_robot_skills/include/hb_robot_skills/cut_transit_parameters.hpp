#pragma once
#include "hb_robot_skills/motion/transit_planner.hpp"
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <stdexcept>
#include <cmath>

namespace hb_robot_skills {
inline motion::TransitPlannerOptions cutTransitSearchParameters(rclcpp::Node& node) {
    motion::TransitPlannerOptions options;
    const auto number=[&](const std::string& name,double fallback,bool allow_zero=false) {
        if(!node.has_parameter(name)) node.declare_parameter<double>(name,fallback);
        const double value=node.get_parameter(name).as_double();
        if(!std::isfinite(value) || value<0.0 || (!allow_zero && value==0.0))
            throw std::invalid_argument(name+" must be finite and "+(allow_zero?"nonnegative":"positive"));
        return value;
    };
    const auto count=[&](const std::string& name,int fallback) {
        if(!node.has_parameter(name)) node.declare_parameter<int>(name,fallback);
        const auto value=node.get_parameter(name).as_int();
        if(value<=0 || value>10000) throw std::invalid_argument(name+" must be in [1,10000]");
        return static_cast<unsigned>(value);
    };
    if(!node.has_parameter("transit.fallback_planners"))
        node.declare_parameter<std::vector<std::string>>("transit.fallback_planners",
            {"RRTConnectkConfigDefault","BiTRRTkConfigDefault","RRTstarkConfigDefault"});
    const auto requested=node.get_parameter("transit.fallback_planners").as_string_array();
    std::set<std::string> unique;
    for(const auto& id:requested) {
        if(std::find(options.fallback_planners.begin(),options.fallback_planners.end(),id)==options.fallback_planners.end() ||
           !unique.insert(id).second) throw std::invalid_argument("Unknown or duplicate transit.fallback_planners entry: "+id);
    }
    options.fallback_planners=requested;
    options.workpiece_clearance_m=number("transit.workpiece_clearance_m",0.010,true);
    options.direct_ptp_time_s=number("transit.ptp_time_s",3.0);
    // Optional post-processing budget, not a control/watchdog timeout. Zero
    // disables simplification; collision/application validation still applies.
    options.ompl_simplify_time_s=number("transit.ompl_simplify_time_s",1.0,true);
    options.guided_ptp_time_s=number("transit.guided_ptp_time_s",2.0);
    options.guided_bridge_rrtconnect_time_s=number("transit.guided_bridge_rrtconnect_time_s",4.0);
    options.guided_bridge_bitrrt_time_s=number("transit.guided_bridge_bitrrt_time_s",5.0);
    options.guided_lift_m=number("transit.guided_lift_m",0.20);
    options.guided_lateral_m=number("transit.guided_lateral_m",0.15,true);
    options.guided_position_tolerance_m=number("transit.guided_position_tolerance_m",0.04,true);
    options.guided_ik_timeout_s=number("transit.guided_ik_timeout_s",0.02);
    options.guided_max_waypoints=count("transit.guided_max_waypoints",8);
    options.guided_max_ik_calls=count("transit.guided_max_ik_calls",150);
    options.guided_max_ptp_calls=count("transit.guided_max_ptp_calls",24);
    options.guided_interleave_lateral_samples=true;
    return options;
}
} // namespace hb_robot_skills
