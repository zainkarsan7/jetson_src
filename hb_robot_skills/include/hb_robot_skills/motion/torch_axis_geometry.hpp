#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <optional>

namespace hb_robot_skills::motion {
// Calibrated torch +Z points OUT of the workpiece; search extends along -Z.
// Keep normal clearance, not distance along the tilted torch, unchanged.
inline std::optional<Eigen::Isometry3d> axisAwareTcpPose(
    const Eigen::Isometry3d& normal_pose, double clearance,
    const Eigen::Matrix3d& orientation) {
  const Eigen::Vector3d n=normal_pose.linear().col(2), a=orientation.col(2);
  const double cosine=n.dot(a);
  if(!normal_pose.matrix().allFinite() || !orientation.allFinite() ||
      !std::isfinite(clearance) || cosine<=1e-8) return std::nullopt;
  Eigen::Isometry3d result=normal_pose;
  result.linear()=orientation;
  result.translation()+=clearance*(a/cosine-n);
  return result;
}
struct TorchSurfaceIntersection {
  Eigen::Vector3d point;
  double normal_clearance=0, axis_distance=0;
};
inline std::optional<TorchSurfaceIntersection> torchSurfaceIntersection(
    const Eigen::Isometry3d& tcp,const Eigen::Vector3d& plane_point,
    const Eigen::Vector3d& outward_normal) {
  if(!tcp.matrix().allFinite() || !plane_point.allFinite() ||
      !outward_normal.allFinite() || outward_normal.norm()<1e-8) return std::nullopt;
  const Eigen::Vector3d n=outward_normal.normalized(), a=tcp.linear().col(2);
  const double cosine=n.dot(a);
  if(cosine<=1e-8) return std::nullopt;
  TorchSurfaceIntersection hit;
  hit.normal_clearance=n.dot(tcp.translation()-plane_point);
  hit.axis_distance=hit.normal_clearance/cosine;
  hit.point=tcp.translation()-hit.axis_distance*a;
  return hit;
}
// Equivalent normal-offset point for checking the ORIGINAL surface path and
// normal-clearance tolerance, even when the TCP has a deliberate lateral offset.
inline std::optional<Eigen::Vector3d> normalOffsetPoint(
    const Eigen::Isometry3d& tcp,const Eigen::Vector3d& plane_point,
    const Eigen::Vector3d& outward_normal) {
  const auto hit=torchSurfaceIntersection(tcp,plane_point,outward_normal);
  if(!hit) return std::nullopt;
  return Eigen::Vector3d(hit->point+hit->normal_clearance*outward_normal.normalized());
}
} // namespace hb_robot_skills::motion
