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
  options.scene=motion::workpieceTransitScene(localCutScene(baseline,context),options.workpiece_clearance_m);
  const auto nominal_scene=motion::workpieceTransitScene(localCutScene(baseline,CutLocalContext{}),options.workpiece_clearance_m);
  options.guide_link=group_.getEndEffectorLink();
  options.guided_check_step_rad=.01;
  options.guided_joint_limits_rad.assign(station.getJointModelGroup(group_name_)->getVariableCount(),1.25);
  options.request_plan_in_scene=[&](auto& group,auto& output,const auto& transit_scene) {
    motion::PlanningBudgetScope::check("coupled station transit");
    declarePlanningPipeline(*node_,group.getPlanningPipelineId());
    return transit_planner_->plan(group,output,transit_scene);
  };
  auto midpoint=entry;entry.interpolate(exit,.5,midpoint);midpoint.update();
  Eigen::Isometry3d world;tf2::fromMsg(context.estimate.pose,world);
  const auto route=planLaserSweep(group_,node_->get_logger(),camera_,LaserLineGeometry(feature,world),
      station,*laser_config_,options,nominal_scene,
      {{"cut_midpoint_hint",midpoint},{"cut_approach_hint",entry},{"cut_retract_hint",exit}}, laser_observer_,feature.name);
  publishLaserStation(route,context,station,baseline);
}

void CutRelocalizer::publishLaserStation(const LaserSweepPlan& route,const CutLocalContext& context,
    const State& station,const planning_scene::PlanningSceneConstPtr& baseline) {
  const auto corrected=motion::workpieceTransitScene(localCutScene(baseline,context),node_->get_parameter("transit.workpiece_clearance_m").as_double());
  const auto nominal_scene=motion::workpieceTransitScene(localCutScene(baseline,CutLocalContext{}),node_->get_parameter("transit.workpiece_clearance_m").as_double());
  const Eigen::Isometry3d mount=station.getGlobalLinkTransform(camera_).inverse()*station.getGlobalLinkTransform(laser_config_->sensor_frame);
  auto msg=laserRouteMessage(route,*laser_config_,mount,station,group_name_,context.context_id,context.feature_id,context.header);
  // Validate with exactly the consumer's rules before making this route reusable.
  std::string reason;
  if(!reuseLaserRoute(msg,context.context_id,context.feature_id,frame_,route.geometry,*laser_config_,mount,
      station,group_name_,corrected,nominal_scene,reason))
    throw std::runtime_error("Coupled laser route validation: "+reason);
  motion::PlanningBudgetScope::check("coupled station route publication");
  laser_route_pub_->publish(msg);
  if(route_observer_) route_observer_(msg);
  RCLCPP_INFO(node_->get_logger(),"[CUT STATION DUAL] feature=%s context=%s camera=frontal laser=full_round_trip_valid localized=%d station_limit_rad=%.3f; retained route still requires inspection approval and live scene validation",
      context.feature_id.c_str(),context.context_id.c_str(),int(context.localized),laser_config_->station_delta);
}

void CutRelocalizer::searchLaserFirst(const hb_perception::ProfileCutFeature& feature,
    const hb_robot_interfaces::msg::ProfileEstimate& estimate,const State& middle,const State& entry,const State& exit,
    const planning_scene::PlanningSceneConstPtr& scene,const LaserStationSearch& selection,const std::function<bool()>& canceled) {
  const auto name="relocalization.station_laser_first_timeout_s";
  if(!node_->has_parameter(name)) node_->declare_parameter<double>(name,60.);
  const auto seconds=node_->get_parameter(name).as_double();
  if(!std::isfinite(seconds)||seconds<=0||seconds>180) throw std::invalid_argument("Invalid laser-first planning budget");
  motion::PlanningBudget budget(seconds,canceled);motion::PlanningBudgetScope scope(budget);
  auto options=cutTransitSearchParameters(*node_);
  options.velocity_scaling=laser_config_->transit_velocity;options.acceleration_scaling=laser_config_->transit_acceleration;
  options.scene=motion::workpieceTransitScene(scene,options.workpiece_clearance_m);
  options.guide_link=group_.getEndEffectorLink();options.guided_check_step_rad=.01;
  options.guided_joint_limits_rad.assign(middle.getJointModelGroup(group_name_)->getVariableCount(),1.25);
  options.request_plan_in_scene=[&](auto& group,auto& output,const auto& collision_scene) {
    motion::PlanningBudgetScope::check("laser-first station transit");
    declarePlanningPipeline(*node_,group.getPlanningPipelineId());return transit_planner_->plan(group,output,collision_scene);
  };
  Eigen::Isometry3d world;tf2::fromMsg(estimate.pose,world);
  planLaserSweep(group_,node_->get_logger(),camera_,LaserLineGeometry(feature,world),middle,*laser_config_,options,scene,
      {{"cut_approach_hint",entry},{"cut_retract_hint",exit}},laser_observer_,feature.name,&selection);
}
} // namespace hb_robot_skills
