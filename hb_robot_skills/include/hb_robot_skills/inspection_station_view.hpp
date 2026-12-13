#pragma once
#include "hb_robot_skills/local_cut_capture.hpp"
#include <limits>

namespace hb_robot_skills {
// All poses and axes here are RGB optical, not the camera housing/tool frame.
struct InspectionViewPolicy {
  double max_angle_rad = 0.2617993877991494; // At most 15 degrees off normal.
  double end_margin_m = 0.005;
  double half_band_m = 0.010;
  double image_margin_px = 8.0;
  double max_range_m = 1.2;
};

struct InspectionViewCheck {
  std::string failed;
  double axis_angle_rad = 0, incidence_rad = 0;
  double pixel_margin = std::numeric_limits<double>::infinity();
  size_t visible = 0, required = 21;
  explicit operator bool() const {return failed.empty();}
};

// Check the complete physical feature, including its ends, rather than only
// the centre or the shortened/recut execution interval. Distortion is supplied
// by the same raw RGB projection used for the acquisition overlay.
template<class Project>
InspectionViewCheck checkInspectionView(const Eigen::Isometry3d& optical_pose,
    const Eigen::Vector3d& start, const Eigen::Vector3d& end,
    const Eigen::Vector3d& outward, const Eigen::Vector3d& axial,
    double width, double height, const InspectionViewPolicy& policy, Project project,
    bool retain_planned_incidence=false) {
  InspectionViewCheck check;
  const auto fail=[&](const char* reason) {check.failed=reason;return check;};
  if(!optical_pose.matrix().allFinite() || !start.allFinite() || !end.allFinite() ||
      !outward.allFinite() || !axial.allFinite() || outward.norm()<1e-6 || axial.norm()<1e-6 ||
      (end-start).norm()<1e-6 || width<=0 || height<=0 ||
      !std::isfinite(policy.max_angle_rad) || policy.max_angle_rad<0 || policy.max_angle_rad>0.7853981634 ||
      !std::isfinite(policy.max_range_m) || policy.max_range_m<=.05 ||
      !std::isfinite(policy.end_margin_m) || policy.end_margin_m<0 ||
      !std::isfinite(policy.half_band_m) || policy.half_band_m<0 ||
      !std::isfinite(policy.image_margin_px) || policy.image_margin_px<0)
    return fail("invalid_view_geometry");
  const Eigen::Vector3d normal=outward.normalized(), centre=(start+end)*.5;
  const Eigen::Vector3d to_camera=optical_pose.translation()-centre;
  if(to_camera.dot(normal)<=.005) return fail("camera_behind_selected_surface");
  const auto angle=[](double cosine){return std::acos(std::clamp(cosine,-1.0,1.0));};
  check.axis_angle_rad=angle(-optical_pose.linear().col(2).dot(normal));
  check.incidence_rad=angle(to_camera.normalized().dot(normal));
  if(check.axis_angle_rad>policy.max_angle_rad+1e-8) return fail("optical_axis_not_front_facing");
  // Merely rotating the camera at a grazing position does not improve the view.
  // A saved station already passed incidence during planning. Small rigid
  // localization shifts must not invalidate that same joint pose at inspection.
  // Keep front-facing optical axis, positive side, range and full-feature framing.
  if(!retain_planned_incidence && check.incidence_rad>policy.max_angle_rad+1e-8)
    return fail("feature_view_too_oblique");
  const Eigen::Vector3d tangent=(end-start).normalized(), along=axial.normalized();
  const Eigen::Vector3d a=start-policy.end_margin_m*tangent, b=end+policy.end_margin_m*tangent;
  const Eigen::Isometry3d camera_from_world=optical_pose.inverse();
  for(int i=0;i<=6;++i) for(int side=-1;side<=1;++side) {
    const Eigen::Vector3d p=camera_from_world*(a+(b-a)*(i/6.0)+side*policy.half_band_m*along);
    if(!p.allFinite() || p.z()<=.05 || p.norm()>policy.max_range_m) {
      check.failed="feature_outside_depth_range";continue;
    }
    const Eigen::Vector2d uv=project(p);
    if(!uv.allFinite()) {check.failed="feature_projection_invalid";continue;}
    const double margin=std::min({uv.x(),uv.y(),width-1-uv.x(),height-1-uv.y()});
    check.pixel_margin=std::min(check.pixel_margin,margin);
    if(margin<policy.image_margin_px) {check.failed="full_feature_outside_image";continue;}
    ++check.visible;
  }
  return check;
}

// Preserve seed image roll, point optical +Z along the inward surface normal.
inline Eigen::Isometry3d frontInspectionPose(const Eigen::Vector3d& camera,
    const Eigen::Vector3d& outward, const Eigen::Matrix3d& seed_rotation) {
  if(!outward.allFinite() || outward.norm()<1e-6)
    throw std::invalid_argument("Invalid inspection surface normal");
  return cutStationLookAt(camera,camera-outward.normalized(),seed_rotation);
}

struct InspectionPoseSample {Eigen::Isometry3d pose;double position_offset=0,roll=0;};
// Finite, repeatable exploration: free optical roll at the seed, then several
// rolls at each translated position. Never perturb the surface viewing axis.
inline std::vector<InspectionPoseSample> inspectionPoseSamples(const Eigen::Isometry3d& nominal,
    double radius, double roll_limit, size_t extra_samples) {
  if(!nominal.matrix().allFinite() || !std::isfinite(radius) || radius<0 ||
      !std::isfinite(roll_limit) || roll_limit<0 || extra_samples>256)
    throw std::invalid_argument("Invalid inspection pose sampling settings");
  std::vector<InspectionPoseSample> samples;
  const auto add=[&](const Eigen::Vector3d& offset,double fraction) {
    if(samples.size()>extra_samples) return;
    InspectionPoseSample sample{nominal,offset.norm(),fraction*roll_limit};
    sample.pose.translation()+=nominal.linear()*offset;
    sample.pose.linear()*=Eigen::AngleAxisd(sample.roll,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    if(std::none_of(samples.begin(),samples.end(),[&](const auto& old){
      return old.pose.matrix().isApprox(sample.pose.matrix(),1e-8);})) samples.push_back(sample);
  };
  for(double roll:{0.,.25,-.25,.5,-.5,.75,-.75,1.}) add(Eigen::Vector3d::Zero(),roll);
  // Back away first to improve full-feature framing; then try nearer/lateral.
  for(double scale:{1.,.5}) for(const Eigen::Vector3d& axis:std::vector<Eigen::Vector3d>{
      -Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitX(),
      -Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY(),-Eigen::Vector3d::UnitY()})
    for(double roll:{0.,.5,-.5,1.}) add(scale*radius*axis,roll);
  return samples;
}
} // namespace hb_robot_skills
