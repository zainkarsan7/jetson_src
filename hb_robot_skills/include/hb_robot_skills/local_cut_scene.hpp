#pragma once
#include <hb_robot_interfaces/msg/cut_local_context.hpp>
#include <hb_robot_interfaces/recovery.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <cmath>
#include <stdexcept>

namespace hb_robot_skills {
using CutLocalContext = hb_robot_interfaces::msg::CutLocalContext;

inline bool cutContextReady(const CutLocalContext& c) {
  return c.localized || c.nominal_fallback_approved;
}

inline bool localBaselineMatches(const CutLocalContext& c,
                                const hb_robot::recovery::State& s) {
  return hb_robot::recovery::sameVersions(c.baseline, s) &&
      c.baseline.scene_id == s.scene_id &&
      c.baseline.cut_environment_id == s.cut_environment_id;
}

inline Eigen::Isometry3d localCorrection(const CutLocalContext& c) {
  const auto& q = c.correction.rotation;
  const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (!std::isfinite(norm) || std::abs(norm-1.0)>1e-5)
    throw std::invalid_argument("Invalid local correction quaternion");
  const Eigen::Isometry3d transform = tf2::transformToEigen(c.correction);
  if (!transform.matrix().allFinite()) throw std::invalid_argument("Invalid local correction");
  return transform;
}

// Always returns a detached copy. Never mutates a PlanningSceneMonitor, publishes
// a scene diff, or changes TaskState versions. Callers recheck the parent identity.
inline planning_scene::PlanningScenePtr localCutScene(
    const planning_scene::PlanningSceneConstPtr& baseline,
    const CutLocalContext& context) {
  if (!baseline) throw std::invalid_argument("Missing parent planning scene");
  auto scene = baseline->diff();
  scene->decoupleParent();
  scene->getWorldNonConst()->removeObject("inspection_workpiece");
  if(context.nominal_fallback_approved && (context.localized ||
      context.context_id.empty() || context.feature_id.empty() ||
      context.header.frame_id!=scene->getPlanningFrame() ||
      !localCorrection(context).matrix().isApprox(Eigen::Matrix4d::Identity(),1e-10)))
    throw std::invalid_argument("Invalid approved nominal fallback context");
  if (!scene->getWorld()->hasObject("wk_workpiece_collision"))
    throw std::runtime_error("Parent workpiece collision object missing");
  if (context.localized) {
    if (context.context_id.empty() || context.feature_id.empty() ||
        context.header.frame_id != scene->getPlanningFrame())
      throw std::invalid_argument("Local context identity/frame mismatch");
    if (!scene->getWorldNonConst()->moveObject("wk_workpiece_collision", localCorrection(context)))
      throw std::runtime_error("Could not construct private workpiece scene");
  }
  return scene;
}
} // namespace hb_robot_skills
