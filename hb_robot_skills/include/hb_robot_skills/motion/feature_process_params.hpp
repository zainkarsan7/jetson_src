#pragma once

#include "hb_robot_skills/motion/cut_planner.hpp"

namespace hb_robot_skills::motion {

// Resolve once for each new feature plan. Adaptation and residual slicing use
// the retained ExecutableCut::parameters rather than the server defaults.
inline CutProcessParams processParamsForFeature(
    const CutProcessParams& defaults, hb_perception::ProfileCutFeatureType type,
    double web_cut_speed_m_s) {
  auto params = defaults;
  if (type == hb_perception::ProfileCutFeatureType::Web)
    params.cut_speed_m_s = web_cut_speed_m_s;
  return params;
}

}  // namespace hb_robot_skills::motion
