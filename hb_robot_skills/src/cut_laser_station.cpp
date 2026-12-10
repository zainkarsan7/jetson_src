#include "hb_robot_skills/cut_relocalizer.hpp"
#include "hb_robot_skills/cut_transit_parameters.hpp"
#include "hb_robot_skills/inspection_laser_route.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"

namespace hb_robot_skills {
void CutRelocalizer::prepareLaserStation(const CutLocalContext& context,
    const hb_perception::ProfileCutFeature& feature,const State& station,
    const State& entry,const State& exit,const planning_scene::PlanningSceneConstPtr& baseline,
    const std::function<bool()>& canceled) {
  if(!laser_required_) return;
  motion::PlanningBudget budget(laser_planning_budget_s_,canceled);
  motion::PlanningBudgetScope scope(budget);
  auto options=cutTransitSearchParameters(*node_);
  options.velocity_scaling=laser_config_->transit_velocity;
  options.acceleration_scaling=laser_config_->transit_acceleration;
  options.scene=localCutScene(baseline,context);options.guide_link=group_.getEndEffectorLink();
  options.guided_check_step_rad=.01;
  options.guided_joint_limits_rad.assign(station.getJointModelGroup(group_name_)->getVariableCount(),1.25);
  options.request_plan=[&](auto& group,auto& output) {
    motion::PlanningBudgetScope::check("coupled station transit");
    declarePlanningPipeline(*node_,group.getPlanningPipelineId());
    return transit_planner_->plan(group,output,options.scene);
  };
  auto midpoint=entry;entry.interpolate(exit,.5,midpoint);midpoint.update();
  Eigen::Isometry3d world;tf2::fromMsg(context.estimate.pose,world);
  const auto route=planLaserSweep(group_,node_->get_logger(),camera_,LaserLineGeometry(feature,world),
      station,*laser_config_,options,localCutScene(baseline,CutLocalContext{}),
      {{"cut_midpoint_hint",midpoint},{"cut_approach_hint",entry},{"cut_retract_hint",exit}}, {},feature.name);
  const Eigen::Isometry3d mount=station.getGlobalLinkTransform(camera_).inverse()*station.getGlobalLinkTransform(laser_config_->sensor_frame);
  auto msg=laserRouteMessage(route,*laser_config_,mount,station,group_name_,context.context_id,feature.name,context.header);
  // Validate with exactly the consumer's rules before making this route reusable.
  std::string reason;
  if(!reuseLaserRoute(msg,context.context_id,feature.name,frame_,route.geometry,*laser_config_,mount,
      station,group_name_,options.scene,localCutScene(baseline,CutLocalContext{}),reason))
    throw std::runtime_error("Coupled laser route validation: "+reason);
  motion::PlanningBudgetScope::check("coupled station route publication");
  laser_route_pub_->publish(msg);
  RCLCPP_INFO(node_->get_logger(),"[CUT STATION DUAL] feature=%s context=%s camera=frontal laser=full_round_trip_valid localized=%d station_limit_rad=%.3f; retained route still requires inspection approval and live scene validation",
      feature.name.c_str(),context.context_id.c_str(),int(context.localized),laser_config_->station_delta);
}
} // namespace hb_robot_skills
