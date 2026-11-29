#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>

namespace hb_robot_skills {
// Coordinates are already in the nominal feature frame. Invert transforms once
// per frame, not once per RGB-D point.
struct LocalFeaturePatch {
  Eigen::Vector2d start, delta;
  double inverse_length_squared, axial_half_band;
  LocalFeaturePatch(const Eigen::Vector2d& a,const Eigen::Vector2d& b,double half_band)
      :start(a),delta(b-a),inverse_length_squared(1.0/delta.squaredNorm()),axial_half_band(half_band) {
    if(!a.allFinite() || !b.allFinite() || delta.squaredNorm()<1e-10 ||
        !std::isfinite(half_band) || half_band<=0) throw std::invalid_argument("Invalid local feature patch");
  }
  double coordinate(const Eigen::Vector3d& p) const {
    return (p.head<2>()-start).dot(delta)*inverse_length_squared;
  }
  Eigen::Vector3d project(const Eigen::Vector3d& p) const {
    Eigen::Vector3d result=p;
    result.head<2>()=start+std::clamp(coordinate(p),0.0,1.0)*delta;
    return result;
  }
  bool contains(const Eigen::Vector3d& p,double margin) const {
    if(!p.allFinite()) return false;
    const double s=coordinate(p);
    return s>=-0.15 && s<=1.15 && std::abs(p.z())<axial_half_band &&
        (p.head<2>()-(start+std::clamp(s,0.0,1.0)*delta)).squaredNorm()<margin*margin;
  }
};

struct LocalCaptureCoverage {
  int frames=0, preferred_frames=8, minimum_frames=3;
  size_t reference_points=0, observed_points=0, minimum_points=100;
  std::string failedGates() const {
    std::string failures;
    const auto add=[&](const char* name){if(!failures.empty()) failures+=",";failures+=name;};
    if(frames<minimum_frames) add("fresh_frames");
    if(reference_points<minimum_points) add("reference_feature_points");
    if(observed_points<minimum_points) add("observed_feature_points");
    return failures;
  }
  std::string detail() const {
    std::ostringstream out;
    out << "scope=selected_feature frames=" << frames << " min_frames=" << minimum_frames
        << " preferred_frames=" << preferred_frames << " reference_voxels=" << reference_points
        << " observed_voxels=" << observed_points << " min_voxels=" << minimum_points;
    return out.str();
  }
};
} // namespace hb_robot_skills
