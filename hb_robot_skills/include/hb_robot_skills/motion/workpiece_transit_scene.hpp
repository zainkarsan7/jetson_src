#pragma once
#include <moveit/planning_scene/planning_scene.h>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace hb_robot_skills::motion {
// Additional transit-only constraint. Normal collision checking, the ACM and
// the production workpiece mesh are unchanged. Distance is measured against
// the real collision geometry, preserving the open space between flanges.
struct WorkpieceTransitClearance {
  planning_scene::PlanningSceneConstPtr source;
  collision_detection::AllowedCollisionMatrix distance_acm;
  planning_scene::StateFeasibilityFn previous;
  double clearance_m;

  double distance(const moveit::core::RobotState& state) const {
    collision_detection::DistanceRequest request;
    request.acm=&distance_acm;
    request.distance_threshold=clearance_m;
    request.enableGroup(source->getRobotModel());
    collision_detection::DistanceResult result;
    source->getCollisionEnvUnpadded()->distanceRobot(request,result,state);
    return result.minimum_distance.distance;
  }
  bool operator()(const moveit::core::RobotState& state,bool verbose) const {
    if(previous && !previous(state,verbose)) return false;
    const double d=distance(state);
    return !std::isnan(d) && d>=clearance_m;
  }
};

inline planning_scene::PlanningSceneConstPtr workpieceTransitScene(
    const planning_scene::PlanningSceneConstPtr& source,double clearance_m) {
  if(!std::isfinite(clearance_m)||clearance_m<0.)
    throw std::invalid_argument("transit.workpiece_clearance_m must be finite and nonnegative");
  if(clearance_m==0.) return source;
  if(!source) throw std::invalid_argument("Transit clearance requires a scene");
  if(const auto* existing=source->getStateFeasibilityPredicate().target<WorkpieceTransitClearance>())
    if(existing->clearance_m==clearance_m) return source;
  const std::string workpiece="wk_workpiece_collision";
  if(!source->getWorld()->hasObject(workpiece))
    throw std::invalid_argument("Transit clearance requires wk_workpiece_collision");
  // MoveIt diff/decouple does not preserve custom feasibility callbacks.
  // Capture the original explicitly before taking the geometry snapshot.
  const auto previous=source->getStateFeasibilityPredicate();
  auto baseline=source->diff();baseline->decoupleParent();
  auto acm=baseline->getAllowedCollisionMatrix();
  // Only the distance query ignores other world objects. The scene's original
  // collision matrix still checks all of them in the usual way.
  for(const auto& id:baseline->getWorld()->getObjectIds()) acm.setEntry(id,true);
  acm.setEntry(workpiece,false);
  for(const auto& link:baseline->getRobotModel()->getLinkModelNames())
    acm.setEntry(workpiece,link,false);
  std::vector<const moveit::core::AttachedBody*> attached;
  baseline->getCurrentState().getAttachedBodies(attached);
  for(const auto* body:attached) acm.setEntry(workpiece,body->getName(),false);
  auto result=baseline->diff();result->decoupleParent();
  result->setStateFeasibilityPredicate(WorkpieceTransitClearance{
      baseline,std::move(acm),previous,clearance_m});
  return result;
}

inline std::string stateFeasibilityFailure(const planning_scene::PlanningSceneConstPtr& scene,
    const moveit::core::RobotState& state) {
  if(scene->isStateFeasible(state)) return {};
  if(const auto* guard=scene->getStateFeasibilityPredicate().target<WorkpieceTransitClearance>()) {
    const auto d=guard->distance(state);
    if(std::isnan(d)||d<guard->clearance_m) {
      std::ostringstream out;out<<"workpiece_transit_clearance distance_mm="<<d*1000
          <<" required_mm="<<guard->clearance_m*1000;
      return out.str();
    }
  }
  return "state_feasibility";
}
} // namespace hb_robot_skills::motion
