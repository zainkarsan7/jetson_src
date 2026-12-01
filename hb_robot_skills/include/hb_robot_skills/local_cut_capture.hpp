#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

namespace hb_robot_skills {
// Distance outside the established, unwrapped endpoint joint envelope. A cut
// endpoint is on its own branch even when the other endpoint is >radius away.
inline double cutStationBranchDistance(const std::vector<double>& q,
    const std::vector<double>& approach,const std::vector<double>& retract) {
  if(q.empty() || q.size()!=approach.size() || q.size()!=retract.size())
    throw std::invalid_argument("Invalid cut branch joint vectors");
  double distance=0;
  for(size_t i=0;i<q.size();++i) {
    if(!std::isfinite(q[i]) || !std::isfinite(approach[i]) || !std::isfinite(retract[i]))
      throw std::invalid_argument("Nonfinite cut branch joint");
    distance=std::max(distance,std::max(std::min(approach[i],retract[i])-q[i],
                                      q[i]-std::max(approach[i],retract[i])));
  }
  return distance;
}

struct CutStationJointSample {
  std::string name;
  std::vector<double> positions;
};
// Interpolate the actual, unwrapped joint branch. A midpoint is only a
// candidate: collision, visibility and both connecting paths are checked later.
inline std::vector<CutStationJointSample> cutStationJointSamples(
    const std::vector<double>& approach,const std::vector<double>& retract) {
  if(approach.empty() || approach.size()!=retract.size())
    throw std::invalid_argument("Invalid station endpoint joints");
  std::vector<CutStationJointSample> samples;
  for(const auto& item:std::vector<std::pair<const char*,double>>{
      {"midpoint",.5},{"approach",0.0},{"retract",1.0},{"quarter",.25},{"three_quarter",.75}}) {
    CutStationJointSample sample{item.first,{}};
    for(size_t j=0;j<approach.size();++j) {
      if(!std::isfinite(approach[j]) || !std::isfinite(retract[j]))
        throw std::invalid_argument("Nonfinite station endpoint joint");
      sample.positions.push_back(approach[j]+item.second*(retract[j]-approach[j]));
    }
    samples.push_back(std::move(sample));
  }
  return samples;
}

inline Eigen::Isometry3d cutStationLookAt(const Eigen::Vector3d& camera,
    const Eigen::Vector3d& target,const Eigen::Matrix3d& reference) {
  if(!camera.allFinite() || !target.allFinite() || (target-camera).norm()<1e-6 ||
      !reference.allFinite() || !(reference.transpose()*reference).isApprox(Eigen::Matrix3d::Identity(),1e-6) ||
      std::abs(reference.determinant()-1)>1e-6)
    throw std::invalid_argument("Invalid station viewing frame");
  const Eigen::Vector3d z=(target-camera).normalized();
  Eigen::Vector3d y=reference.col(1)-reference.col(1).dot(z)*z;
  Eigen::Vector3d x;
  if(y.norm()>1e-6) {y.normalize();x=y.cross(z).normalized();}
  else {x=reference.col(0)-reference.col(0).dot(z)*z;x.normalize();}
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.translation()=camera;
  pose.linear().col(0)=x;pose.linear().col(1)=z.cross(x).normalized();pose.linear().col(2)=z;
  return pose;
}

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
