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
