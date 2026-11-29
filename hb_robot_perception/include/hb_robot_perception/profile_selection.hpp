#pragma once
#include "hb_robot_perception/profile_types.hpp"
#include <algorithm>
#include <cmath>

namespace hb_perception {
// The RMS difference is a geometric discrimination measure, not a probability.
// A local patch can fit several sections extremely well. Do not break that tie
// by library ordering, point density, or a single tiny residual improvement.
inline bool profileIdentitySeparated(const std::vector<ProfileMatch>& ranked,
                                     double min_margin_m,
                                     double min_relative_margin) {
    if (ranked.empty() || !std::isfinite(ranked.front().rms_dist)) return false;
    if (ranked.size()==1) return true; // explicitly constrained candidate library
    const double best=ranked[0].rms_dist, runner_up=ranked[1].rms_dist;
    if (!std::isfinite(runner_up)) return false;
    return runner_up-best >= std::max(min_margin_m, min_relative_margin*runner_up);
}
} // namespace hb_perception
