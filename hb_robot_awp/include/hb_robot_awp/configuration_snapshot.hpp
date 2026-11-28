#pragma once
#include <hb_robot_awp/msg/awp_configuration.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

namespace awp_excitation {

// Reject repeated/cached observations: averaging the same TF repeatedly does
// not reduce noise. Input is a common-time TF2 lookup, not two latest poses.
inline bool addConfigurationSample(hb_robot_awp::msg::AwpConfiguration& result,
    const geometry_msgs::msg::TransformStamped& input,
    int64_t capture_start_ns, int64_t now_ns, double max_age_s) {
  const auto& stamp=input.header.stamp;
  if(stamp.sec<0 || stamp.nanosec>=1000000000u) return false;
  const int64_t stamp_ns=int64_t(stamp.sec)*1000000000LL+stamp.nanosec;
  const double age_s=double(now_ns-stamp_ns)*1e-9;
  if(input.header.frame_id!=result.reference_frame || input.child_frame_id!=result.platform_frame ||
     stamp_ns<=capture_start_ns || age_s < -0.03 || age_s>max_age_s) return false;
  if(!result.samples.empty()) {
    const auto& last=result.samples.back().header.stamp;
    if(stamp_ns<=int64_t(last.sec)*1000000000LL+last.nanosec) return false;
  }
  const auto& t=input.transform.translation;const auto& q=input.transform.rotation;
  for(double v:{t.x,t.y,t.z,q.x,q.y,q.z,q.w}) if(!std::isfinite(v)) return false;
  const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
  if(!std::isfinite(norm) || norm<1e-6) return false;
  auto normalized=input;auto& rotation=normalized.transform.rotation;
  rotation.x/=norm;rotation.y/=norm;rotation.z/=norm;rotation.w/=norm;
  result.samples.push_back(std::move(normalized));
  result.accepted_samples=static_cast<uint32_t>(result.samples.size());
  return true;
}

// Translation mean and sign-aligned quaternion mean for a stationary burst.
// Raw samples and spread are retained, including when the burst is partial.
inline void summarizeConfiguration(hb_robot_awp::msg::AwpConfiguration& result) {
  const auto n=result.samples.size();
  result.accepted_samples=static_cast<uint32_t>(n);
  result.valid=n>0;result.complete=n>=result.requested_samples && n>0;
  result.spread_available=n>1;
  if(!n) {result.reason="unavailable: no fresh distinct marker transforms";return;}
  result.header=result.samples.back().header;
  result.mean_transform=result.samples.back();
  auto& mean=result.mean_transform.transform;
  const auto reference=result.samples.front().transform.rotation;
  std::array<double,4> sum{};
  mean.translation.x=mean.translation.y=mean.translation.z=0;
  for(const auto& sample:result.samples) {
    const auto& t=sample.transform.translation;const auto& q=sample.transform.rotation;
    mean.translation.x+=t.x/n;mean.translation.y+=t.y/n;mean.translation.z+=t.z/n;
    const double sign=q.x*reference.x+q.y*reference.y+q.z*reference.z+q.w*reference.w<0 ? -1 : 1;
    sum[0]+=sign*q.x;sum[1]+=sign*q.y;sum[2]+=sign*q.z;sum[3]+=sign*q.w;
  }
  double norm=0;for(double v:sum) norm+=v*v;norm=std::sqrt(norm);
  if(norm<1e-6 || !std::isfinite(norm)) {
    result.valid=false;result.complete=false;result.reason="ambiguous rotation mean";return;
  }
  auto& q=mean.rotation;q.x=sum[0]/norm;q.y=sum[1]/norm;q.z=sum[2]/norm;q.w=sum[3]/norm;
  std::array<double,3> variance{};double angle_sq=0;
  for(const auto& sample:result.samples) {
    const auto& t=sample.transform.translation;const auto& r=sample.transform.rotation;
    variance[0]+=std::pow(t.x-mean.translation.x,2);
    variance[1]+=std::pow(t.y-mean.translation.y,2);
    variance[2]+=std::pow(t.z-mean.translation.z,2);
    const double angle=2*std::acos(std::clamp(std::abs(q.x*r.x+q.y*r.y+q.z*r.z+q.w*r.w),0.0,1.0));
    angle_sq+=angle*angle;
  }
  if(n>1) {
    result.translation_stddev_m.x=std::sqrt(variance[0]/(n-1));
    result.translation_stddev_m.y=std::sqrt(variance[1]/(n-1));
    result.translation_stddev_m.z=std::sqrt(variance[2]/(n-1));
  }
  result.rotation_rms_rad=std::sqrt(angle_sq/n);
  result.reason=result.complete ? "complete" : "partial: fewer distinct samples than requested";
}
} // namespace awp_excitation
