#pragma once
#include <hb_robot_interfaces/recovery.hpp>
#include <hb_robot_perception/profile_types.hpp>
#include <hb_robot_skills/kerf_observation.hpp>
#include <algorithm>
#include <tf2_eigen/tf2_eigen.hpp>
#include <optional>
#include <functional>
#include <limits>

namespace hb_robot_skills {
enum class RayEvidence { UNKNOWN, OPEN, MATERIAL };
enum class KerfRayReason {
  BEHIND_CAMERA, OUTSIDE_IMAGE, NO_MODEL_INTERVAL, WRONG_FRONT_FACE, OUTSIDE_SLIT,
  INVALID_DEPTH, BEFORE_MODEL, BOUNDARY_UNCERTAIN, BEYOND_BACK, INSIDE_MATERIAL,
  GRAZING_VIEW, OUTSIDE_FEATURE, OTHER_SURFACE, OUTSIDE_BAND
};
inline const char* rayReasonName(KerfRayReason r) {
  static constexpr const char* names[]={"behind_camera","outside_image","no_model_interval",
    "wrong_front_face","outside_slit","invalid_depth","before_model","boundary_uncertain",
    "beyond_back","inside_material","grazing_view","outside_feature","other_surface","outside_band"};
  return names[static_cast<unsigned>(r)];
}
inline const char* rayEvidenceName(RayEvidence e) {
  return e==RayEvidence::OPEN?"OPEN":e==RayEvidence::MATERIAL?"MATERIAL":"UNKNOWN";
}
// All positions/directions below are in the cut frame. Diagnostic data only.
struct KerfRayTrace {
  std::string feature;
  int bin=-1, sample=-1, u=-1, v=-1;
  int64_t stamp_ns=0;
  double s=std::numeric_limits<double>::quiet_NaN();
  double measured=std::numeric_limits<double>::quiet_NaN(), entry=measured, exit=measured;
  double entry_offset=measured, axial_max=measured;
  bool within=false, target_valid=false, direction_valid=false, retained=false;
  RayEvidence kind=RayEvidence::UNKNOWN;
  KerfRayReason reason=KerfRayReason::INVALID_DEPTH;
  Eigen::Vector3d target=Eigen::Vector3d::Zero(), origin=target, direction=target;
};
using KerfTraceCallback=std::function<void(const KerfRayTrace&)>;
inline KerfRayReason kerfDepthReason(const std::pair<double,double>& material,
    double measured,double uncertainty) {
  if(!std::isfinite(measured) || measured<=0) return KerfRayReason::INVALID_DEPTH;
  if(measured-uncertainty>material.second) return KerfRayReason::BEYOND_BACK;
  if(measured-uncertainty>material.first && measured+uncertainty<material.second)
    return KerfRayReason::INSIDE_MATERIAL;
  if(measured+uncertainty<material.first) return KerfRayReason::BEFORE_MODEL;
  return KerfRayReason::BOUNDARY_UNCERTAIN;
}
struct KerfRayConfig {
  double depth_uncertainty=0.002; // Must include sensor AND registration uncertainty.
  double half_kerf_width=0.001;
  double bin_width=0.002;       // Reported verification is at this spatial resolution.
  bool allow_sampled_open_verdict=false; // Explicitly opt into the sampled geometric test.
};
// Returns the first material interval of a closed straight-sided profile. Curves,
// tangencies and a camera inside the model are deliberately unsupported.
inline std::optional<std::pair<double,double>> materialRayInterval(
    const hb_perception::ProfileModel& profile,const Eigen::Vector3d& origin,
    const Eigen::Vector3d& direction) {
  auto cross=[](const Eigen::Vector2d& a,const Eigen::Vector2d& b){return a.x()*b.y()-a.y()*b.x();};
  std::vector<double> hits;
  for(const auto& primitive:profile.boundary) {
    const auto* line=std::get_if<hb_perception::LineSegment2D>(&primitive);
    if(!line) return std::nullopt;
    const Eigen::Vector2d a=line->a.cast<double>(),edge=line->b.cast<double>()-a;
    const Eigen::Vector2d d=direction.head<2>(),offset=a-origin.head<2>();
    const double denominator=cross(d,edge);
    if(std::abs(denominator)<1e-10) continue;
    const double t=cross(offset,edge)/denominator,u=cross(offset,d)/denominator;
    if(t>0 && u>=0 && u<=1) hits.push_back(t);
  }
  std::sort(hits.begin(),hits.end());
  hits.erase(std::unique(hits.begin(),hits.end(),[](double a,double b){return std::abs(a-b)<1e-6;}),hits.end());
  if(hits.size()<2 || hits.size()%2 || hits[1]-hits[0]<1e-5) return std::nullopt;
  return std::make_pair(hits[0],hits[1]);
}
inline RayEvidence classifyKerfRay(const std::pair<double,double>& material,
    double measured_distance,double uncertainty,bool ray_stays_in_kerf) {
  if(!ray_stays_in_kerf || !std::isfinite(measured_distance) || measured_distance<=0 ||
     !std::isfinite(uncertainty) || uncertainty<=0) return RayEvidence::UNKNOWN;
  // A valid measured return beyond the back surface provides free-space evidence.
  // Zero/NaN/no-return depth is UNKNOWN, never OPEN.
  if(measured_distance-uncertainty>material.second) return RayEvidence::OPEN;
  // A return whose entire uncertainty interval lies inside material is a bridge.
  // Boundary hits are ambiguous (calibration error or remaining surface).
  if(measured_distance-uncertainty>material.first &&
     measured_distance+uncertainty<material.second) return RayEvidence::MATERIAL;
  return RayEvidence::UNKNOWN;
}
inline hb_robot::recovery::Evidence initializeEvidence(
    const hb_perception::ProfileModel& profile,const std::vector<std::string>& required,
    const KerfRayConfig& config) {
  hb_robot::recovery::Evidence evidence;evidence.required_segments=required;
  for(const auto& name:required) {
    auto it=std::find_if(profile.cut_features.begin(),profile.cut_features.end(),
      [&](const auto& f){return f.name==name;});
    if(it==profile.cut_features.end()) throw std::invalid_argument("Unknown required cut feature");
    double length=(it->end-it->start).norm();
    if(it->type==hb_perception::ProfileCutFeatureType::Web) length-=0.025;
    if(length<=0 || config.bin_width<=0) throw std::invalid_argument("Invalid kerf bin geometry");
    const size_t count=static_cast<size_t>(std::ceil(length/config.bin_width));
    if(count>10000) throw std::invalid_argument("Kerf bin budget exceeded");
    for(size_t i=0;i<count;++i) {
      hb_robot_interfaces::msg::KerfSegmentEvidence bin;
      bin.interval.segment_id=name;bin.interval.s0=double(i)/count;bin.interval.s1=double(i+1)/count;
      evidence.segments.push_back(bin);
    }
  }
  return evidence;
}
// Fuse three depth rays across each bin. A residual observation is sticky: another
// viewpoint cannot average it away. This is a resolution-limited geometric test,
// not a mechanical proof of separation or a calibrated probability estimate.
inline void accumulateKerfEvidence(hb_robot::recovery::Evidence& evidence,
    const hb_perception::ProfileModel& profile,const hb_perception::Observation& observation,
    const Eigen::Isometry3d& world_from_cut,const KerfRayConfig& config,
    const std::function<void(const std::string&,double,RayEvidence,double,double,double,bool)>& trace = {},
    const KerfTraceCallback& diagnostic = {}) {
  const auto cut_from_camera=world_from_cut.inverse()*tf2::transformToEigen(observation.camera_pose);
  const auto camera_from_cut=cut_from_camera.inverse();
  const hb_perception::ValidatedRGBDView depth(observation);
  const auto& info=depth.info();
  const hb_perception::RawCameraProjection projection(info);
  const auto camera_rays=hb_perception::rawCameraRays(info);
  int bin_index=-1;
  for(auto& bin:evidence.segments) {
    ++bin_index;
    if(bin.residual_fraction>0) continue;
    const auto it=std::find_if(profile.cut_features.begin(),profile.cut_features.end(),
      [&](const auto& f){return f.name==bin.interval.segment_id;});
    if(it==profile.cut_features.end()) continue;
    Eigen::Vector2d start=it->start.cast<double>(),end=it->end.cast<double>();
    if(it->type==hb_perception::ProfileCutFeatureType::Web) {
      const Eigen::Vector2d tangent=(end-start).normalized();start+=0.0125*tangent;end-=0.0125*tangent;
    }
    unsigned open=0,material=0;
    int sample_index=0;
    for(double f:{0.0,0.5,1.0}) {
      const double s=bin.interval.s0+f*(bin.interval.s1-bin.interval.s0);
      double measured=std::numeric_limits<double>::quiet_NaN(),entry_distance=measured,exit_distance=measured;
      bool within=false;
      KerfRayTrace detail;detail.feature=bin.interval.segment_id;detail.bin=bin_index;
      detail.stamp_ns=observation.stamp.nanoseconds();
      detail.sample=sample_index++;detail.s=s;detail.origin=cut_from_camera.translation();
      auto emit=[&](RayEvidence kind,KerfRayReason reason) {
        if(trace) trace(bin.interval.segment_id,s,kind,measured,entry_distance,exit_distance,within);
        if(diagnostic) {
          detail.kind=kind;detail.reason=reason;detail.measured=measured;
          detail.entry=entry_distance;detail.exit=exit_distance;detail.within=within;
          diagnostic(detail);
        }
      };
      const Eigen::Vector2d xy=start+s*(end-start);
      const Eigen::Vector3d target(xy.x(),xy.y(),0);
      detail.target=target;detail.target_valid=true;
      const Eigen::Vector3d camera_target=camera_from_cut*target;
      if(camera_target.z()<=0) {emit(RayEvidence::UNKNOWN,KerfRayReason::BEHIND_CAMERA);continue;}
      const auto pixel=projection.project(camera_target);
      if(!pixel.allFinite() || pixel.x() < -1 || pixel.y() < -1 ||
          pixel.x() > depth.width() || pixel.y() > depth.height()) {
        emit(RayEvidence::UNKNOWN,KerfRayReason::OUTSIDE_IMAGE);continue;
      }
      const int u=std::lround(pixel.x()),v=std::lround(pixel.y());
      detail.u=u;detail.v=v;
      if(u<0 || v<0 || std::uint32_t(u)>=depth.width() || std::uint32_t(v)>=depth.height()) {emit(RayEvidence::UNKNOWN,KerfRayReason::OUTSIDE_IMAGE);continue;}
      const double z=depth.depthMetres(u,v);
      const Eigen::Vector3d pixel_ray=camera_rays->ray(u,v);
      if(!pixel_ray.allFinite()) {emit(RayEvidence::UNKNOWN,KerfRayReason::INVALID_DEPTH);continue;}
      const Eigen::Vector3d direction=cut_from_camera.linear()*pixel_ray.normalized();
      detail.direction=direction;detail.direction_valid=true;
      measured=z*pixel_ray.norm();
      const auto interval=materialRayInterval(profile,cut_from_camera.translation(),direction);
      if(!interval) {emit(RayEvidence::UNKNOWN,KerfRayReason::NO_MODEL_INTERVAL);continue;}
      entry_distance=interval->first;exit_distance=interval->second;
      const auto entry=cut_from_camera.translation()+interval->first*direction;
      const auto exit=cut_from_camera.translation()+interval->second*direction;
      // Reject rays hitting a different front face or leaving the transverse slit.
      detail.entry_offset=(entry.head<2>()-xy).norm();
      detail.axial_max=std::max(std::abs(entry.z()),std::abs(exit.z()));
      if(detail.entry_offset>config.bin_width) {emit(RayEvidence::UNKNOWN,KerfRayReason::WRONG_FRONT_FACE);continue;}
      if(detail.axial_max>config.half_kerf_width) {emit(RayEvidence::UNKNOWN,KerfRayReason::OUTSIDE_SLIT);continue;}
      within=true;
      const auto kind=classifyKerfRay(*interval,z*pixel_ray.norm(),
        config.depth_uncertainty,true);
      open+=kind==RayEvidence::OPEN;material+=kind==RayEvidence::MATERIAL;
      emit(kind,kerfDepthReason(*interval,measured,config.depth_uncertainty));
    }
    if(material) {
      bin.observed_fraction=1;bin.residual_fraction=1;bin.open_fraction=0;
      bin.confidence=1;bin.through_thickness_observed=false;
    } else if(open==3) {
      bin.observed_fraction=1;bin.open_fraction=1;bin.confidence=1;
      bin.through_thickness_observed=config.allow_sampled_open_verdict;
    }
  }
  double observed=0,open=0;
  for(const auto& bin:evidence.segments) {observed+=bin.observed_fraction;open+=bin.open_fraction;}
  if(!evidence.segments.empty()) {
    evidence.observed_fraction=observed/evidence.segments.size();
    evidence.open_fraction=open/evidence.segments.size();evidence.unknown_fraction=1-evidence.observed_fraction;
  }
}
} // namespace hb_robot_skills
