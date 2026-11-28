#pragma once
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <string>

namespace awp_excitation {
using SampleClock = std::chrono::steady_clock;
struct ImuSample {
  SampleClock::time_point measured;
  std::array<double,6> values; // acceleration xyz, angular velocity xyz, sensor frame
};
struct SettlingPolicy {
  double max_age_s=0.3, window_s=0.5, min_rate_hz=0;
  double accel_rms_limit=0.20, gyro_rms_limit=0.025;
  double max_future_stamp_s=0.005;
};
enum class ImuSampleRejection { NONE, MALFORMED, FUTURE_STAMP, STALE_STAMP, OUT_OF_ORDER, COUNT };

inline ImuSampleRejection sampleAgeRejection(double age_s, const SettlingPolicy& policy) {
  if(!std::isfinite(age_s)) return ImuSampleRejection::MALFORMED;
  if(age_s < -policy.max_future_stamp_s) return ImuSampleRejection::FUTURE_STAMP;
  if(age_s > policy.max_age_s) return ImuSampleRejection::STALE_STAMP;
  return ImuSampleRejection::NONE;
}
struct SettlingResult {
  bool fresh=false, settled=false;
  size_t count=0;
  double age_s=std::numeric_limits<double>::infinity(), span_s=0, rate_hz=0, max_gap_s=0;
  double accel_rms=std::numeric_limits<double>::quiet_NaN();
  double gyro_rms=std::numeric_limits<double>::quiet_NaN();
  std::string reason="missing";
};

// Measurement continuity only: never use the grace period to claim freshness
// or settling. A missing channel has no last measurement to bridge.
inline bool withinDropoutGrace(const std::deque<ImuSample>& samples,
    const SettlingPolicy& policy, SampleClock::time_point now, double grace_s) {
  if(samples.empty() || !std::isfinite(grace_s) || grace_s<0) return false;
  const double age=std::chrono::duration<double>(now-samples.back().measured).count();
  return age>=0 && age<=policy.max_age_s+grace_s;
}

// Evaluate a time window ending at the last real sample, not at the poll instant.
// Separate freshness prevents an old, quiet window from satisfying settling.
inline SettlingResult evaluateSettling(const std::deque<ImuSample>& samples,
    const SettlingPolicy& policy, SampleClock::time_point now) {
  SettlingResult out;
  if(samples.empty()) return out;
  out.age_s=std::chrono::duration<double>(now-samples.back().measured).count();
  out.fresh=out.age_s>=0 && out.age_s<=policy.max_age_s;
  const auto cutoff=samples.back().measured-std::chrono::duration<double>(policy.window_s);
  std::array<double,6> mean{},m2{};
  SampleClock::time_point first{},previous{};
  for(const auto& sample:samples) if(sample.measured>=cutoff) {
    if(!out.count) first=sample.measured;
    else out.max_gap_s=std::max(out.max_gap_s,
        std::chrono::duration<double>(sample.measured-previous).count());
    previous=sample.measured;
    ++out.count;
    for(size_t k=0;k<6;++k) {
      const double delta=sample.values[k]-mean[k];
      mean[k]+=delta/out.count;
      m2[k]+=delta*(sample.values[k]-mean[k]);
    }
  }
  out.span_s=std::chrono::duration<double>(samples.back().measured-first).count();
  if(out.count>1 && out.span_s>0) out.rate_hz=(out.count-1)/out.span_s;
  out.accel_rms=std::sqrt(std::max(0.0,(m2[0]+m2[1]+m2[2])/out.count));
  out.gyro_rms=std::sqrt(std::max(0.0,(m2[3]+m2[4]+m2[5])/out.count));
  if(!out.fresh) out.reason="stale";
  else if(out.count<10 || out.span_s+1e-9<policy.window_s*0.9) out.reason="window_incomplete";
  else if(out.rate_hz+1e-6<policy.min_rate_hz) out.reason="rate_below_minimum";
  else if(out.max_gap_s>policy.max_age_s) out.reason="gap_in_window";
  else if(!std::isfinite(out.accel_rms) || !std::isfinite(out.gyro_rms) ||
          out.accel_rms>policy.accel_rms_limit || out.gyro_rms>policy.gyro_rms_limit)
    out.reason="not_settled";
  else {out.settled=true;out.reason="settled";}
  return out;
}
} // namespace awp_excitation
