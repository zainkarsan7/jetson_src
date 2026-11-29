#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace hb_robot_skills::motion {
using SectionEdges = std::vector<std::pair<Eigen::Vector2d,Eigen::Vector2d>>;
inline double cross2(const Eigen::Vector2d& a,const Eigen::Vector2d& b) {
  return a.x()*b.y()-a.y()*b.x();
}
// First-hit visibility for a prismatic profile. Intersections at the sampled
// surface are allowed; any earlier boundary intersection blocks the sample.
inline bool profileRayVisible(const Eigen::Vector2d& camera,const Eigen::Vector2d& point,
                              const SectionEdges& edges) {
  const Eigen::Vector2d ray=point-camera;
  if(!camera.allFinite() || !point.allFinite() || ray.norm()<1e-8) return false;
  const double epsilon=1e-5/ray.norm();
  for(const auto& edge:edges) {
    const Eigen::Vector2d segment=edge.second-edge.first, offset=edge.first-camera;
    const double denominator=cross2(ray,segment);
    if(std::abs(denominator)<1e-12) {
      if(std::abs(cross2(offset,ray))>1e-10) continue;
      const double a=offset.dot(ray)/ray.squaredNorm();
      const double b=(edge.second-camera).dot(ray)/ray.squaredNorm();
      if(std::max(a,b)>epsilon && std::min(a,b)<1-epsilon) return false;
      continue;
    }
    const double t=cross2(offset,segment)/denominator;
    const double u=cross2(offset,ray)/denominator;
    if(t>epsilon && t<1-epsilon && u>=-1e-9 && u<=1+1e-9) return false;
  }
  return true;
}
// Camera body convention: +X forward, +Y left, +Z up.
inline bool profileInFrustum(const Eigen::Isometry3d& camera,const Eigen::Vector3d& point,
                             double horizontal_fov,double vertical_fov,double range) {
  const Eigen::Vector3d p=camera.inverse()*point;
  return p.allFinite() && p.x()>0.02 && p.norm()<=range &&
      std::abs(p.y())<=p.x()*std::tan(horizontal_fov*.5) &&
      std::abs(p.z())<=p.x()*std::tan(vertical_fov*.5);
}
} // namespace hb_robot_skills::motion
