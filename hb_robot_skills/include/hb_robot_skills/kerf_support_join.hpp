#pragma once
#include <hb_robot_interfaces/msg/kerf_identification.hpp>
#include <hb_robot_interfaces/msg/kerf_observation.hpp>
#include <hb_robot_interfaces/msg/kerf_evidence.hpp>
#include <hb_robot_interfaces/recovery.hpp>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <string>

namespace hb_robot_skills {
// Destination/candidate choice only. The BT retains live authorization,
// provenance validation, planning and explicit recut approval.
inline std::vector<hb_robot::recovery::Interval> kerfRecutIntervals(
    const hb_robot_interfaces::msg::KerfEvidence& e) {
  const auto verdict=hb_robot::recovery::evaluateOperationalSupport(e);
  return hb_robot::recovery::repairRequired(verdict.status)?
      hb_robot::recovery::repairIntervals(verdict.residuals):std::vector<hb_robot::recovery::Interval>{};
}
inline std::string kerfRecutSummary(const hb_robot_interfaces::msg::KerfEvidence& e) {
  const auto intervals=kerfRecutIntervals(e);
  if(intervals.empty()) return "none";
  std::ostringstream out;out<<std::fixed<<std::setprecision(6);
  for(size_t i=0;i<intervals.size();++i) {
    if(i) out<<"; ";
    const auto& interval=intervals[i];
    out<<interval.segment_id<<"[s0="<<interval.s0<<",s1="<<interval.s1<<"]";
  }
  return out.str();
}
// Missing telemetry/sample coverage is a measurement request, not evidence of
// failed cutting. Reuse the evaluator's exclusions so edge handling is identical.
inline std::vector<hb_robot::recovery::Interval> kerfMeasurementIntervals(
    const hb_robot_interfaces::msg::KerfEvidence& e,bool gap_only=false) {
  const auto verdict=hb_robot::recovery::evaluateOperationalSupport(e);
  auto residuals=verdict.residuals;
  residuals.insert(residuals.end(),verdict.measurements.begin(),verdict.measurements.end());
  std::vector<hb_robot::recovery::Interval> pending;
  for(const auto& id:e.identifications) for(const auto& bin:id.bins) {
    if(bin.verdict!=bin.UNKNOWN) continue;
    if(!hb_robot::recovery::kerfGapLedPolicy(id.support_policy) &&
        !(bin.gap_coverage<1.-1e-8 || (!gap_only && bin.process_coverage<1.-1e-8))) continue;
    for(const auto& r:residuals) if(r.segment_id==id.feature_id &&
        std::min(r.s1,bin.s1)>std::max(r.s0,bin.s0)+1e-10) {
      hb_robot::recovery::Interval interval;
      interval.segment_id=id.feature_id;interval.s0=bin.s0;interval.s1=bin.s1;
      pending.push_back(interval);break;
    }
  }
  return hb_robot::recovery::repairIntervals(pending);
}
inline std::string kerfMeasurementSummary(const hb_robot_interfaces::msg::KerfEvidence& e) {
  std::ostringstream out;out<<std::fixed<<std::setprecision(6);
  const auto intervals=kerfMeasurementIntervals(e);
  for(size_t i=0;i<intervals.size();++i) {
    if(i) out<<"; ";
    out<<intervals[i].segment_id<<"[s0="<<intervals[i].s0<<",s1="<<intervals[i].s1<<"]";
  }
  return intervals.empty()?"none":out.str();
}
inline bool kerfMeasurementBlocksRecut(const hb_robot_interfaces::msg::KerfEvidence& e) {
  const bool gap_led=std::all_of(e.identifications.begin(),e.identifications.end(),
      [](const auto& id){return hb_robot::recovery::kerfGapLedPolicy(id.support_policy);});
  return !kerfMeasurementIntervals(e).empty() && (!gap_led || kerfRecutIntervals(e).empty());
}
inline bool kerfStationRecutRequired(const hb_robot_interfaces::msg::KerfEvidence& e) {
  return e.use_kerf_support && e.required_segments.size()==1 && !kerfRecutIntervals(e).empty();
}
inline std::string kerfSupportMismatch(
    const hb_robot_interfaces::msg::KerfIdentification& id,
    const hb_robot_interfaces::msg::KerfObservation& ob) {
  if(id.inspection_id!=ob.inspection_id) return "inspection_id";
  if(id.cut_id!=ob.cut_id) return "cut_id";
  if(id.feature_id!=ob.feature_name) return "feature_id";
  if(id.source_plan_id!=ob.source_plan_id) return "source_plan_id";
  if(id.source_execution_version!=ob.source_execution_version) return "source_execution_version";
  if(id.geometry_version!=ob.geometry_version) return "geometry_version";
  if(id.pose_version!=ob.pose_version) return "pose_version";
  if(id.local_context_id!=ob.local_context.context_id) return "local_context_id";
  if(!id.frames) return "no_processed_frames";
  if(id.bins.empty()) return "no_bins";
  return "none";
}
inline bool kerfObservationProcessed(
    const hb_robot_interfaces::msg::KerfIdentification& id,
    const hb_robot_interfaces::msg::KerfObservation& ob) {
  return kerfSupportMismatch(id,ob)=="none" && id.header.stamp==ob.header.stamp &&
      id.header.frame_id==ob.header.frame_id;
}
inline bool kerfObservationRejected(
    const hb_robot_interfaces::msg::KerfIdentification& id,
    const hb_robot_interfaces::msg::KerfObservation& ob) {
  return id.identification=="FRAME_REJECTED" && id.frames==0 && id.bins.empty() &&
      kerfSupportMismatch(id,ob)=="no_processed_frames" &&
      id.header.stamp==ob.header.stamp && id.header.frame_id==ob.header.frame_id;
}
}
