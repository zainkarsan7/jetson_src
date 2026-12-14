#pragma once
#include <hb_robot_interfaces/msg/kerf_evidence.hpp>
#include <hb_robot_interfaces/msg/task_state.hpp>
#include <hb_robot_interfaces/supervision_policy.hpp>
#include <hb_robot_interfaces/kerf_support_score.hpp>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace hb_robot::recovery {
using State = hb_robot_interfaces::msg::TaskState;
using Interval = hb_robot_interfaces::msg::CutInterval;
using Evidence = hb_robot_interfaces::msg::KerfEvidence;
inline bool validInterval(const Interval& i) {
  return !i.segment_id.empty() && std::isfinite(i.s0) && std::isfinite(i.s1) &&
    i.s0 >= 0 && i.s1 <= 1 && i.s0 < i.s1;
}
inline bool overlaps(const Interval& a, const Interval& b) {
  return a.segment_id == b.segment_id && a.s0 < b.s1 && b.s0 < a.s1;
}
inline bool planningPermitted(const State& s) {
  supervision::Evidence e;
  e.scene_valid = s.scene_valid;
  e.fault = s.process_fault_active || s.motion_fault_active;
  return supervision::decide(e, supervision::Operation::Plan) == supervision::Decision::Allow;
}
inline bool geometryPermitted(const State& s) {
  supervision::Evidence e;
  e.fresh = true; // The caller must additionally check transport age.
  e.authorized = s.supervision_valid && s.imu_stable;
  // Continuation uses TaskState authorization. New operations additionally
  // require fresh, stable PlatformSupervision at their admission gate.
  e.fault = s.process_fault_active || s.motion_fault_active;
  e.pose_valid = s.workpiece_pose_valid;
  e.scene_valid = s.scene_valid;
  return supervision::decide(e, supervision::Operation::ContinueMotion) == supervision::Decision::Allow;
}
inline bool sameVersions(const State& a, const State& b) {
  return a.geometry_version == b.geometry_version && a.pose_version == b.pose_version &&
    a.scene_version == b.scene_version;
}
struct Verdict {
  uint8_t status = State::INVALID_OBSERVATION;
  std::vector<Interval> residuals;
  std::vector<Interval> measurements; // Gap-led unresolved evidence, never automatic recuts.
  std::string reason = "not_evaluated";
};
// Evidence interpretation only, never motion authorization. Unknown support is
// a conservative recut candidate, not a claim that material was observed.
// Shared by InspectCut's endpoint choice and the BT's residual evaluation.
inline Verdict evaluateOperationalSupport(const Evidence& e) {
  Verdict v;
  const auto fraction=[](double x){return std::isfinite(x)&&x>=0&&x<=1;};
  const auto fail=[](const std::string& reason){Verdict bad;bad.reason=reason;return bad;};
  std::set<std::string> scope(e.required_segments.begin(),e.required_segments.end()),seen;
  if(!e.use_kerf_support || scope.empty() || scope.size()!=e.required_segments.size() || scope.count(""))
    return fail("invalid_support_scope");
  size_t unknown=0,negative=0,green=0,count=0,unassessed=0,join_supported=0;
  for(const auto& id:e.identifications) {
    if(!scope.count(id.feature_id) || !seen.insert(id.feature_id).second || id.cut_id!=e.cut_id ||
       id.geometry_version!=e.geometry_version || id.pose_version!=e.pose_version ||
       id.local_context_id!=e.local_context_id || !id.inspection_id || !id.frames ||
       id.source_plan_id.empty() || !id.source_execution_version ||
       !std::isfinite(id.acceptance_threshold) || id.acceptance_threshold<=.5 || id.acceptance_threshold>1.)
      return fail("support_identity_mismatch");
    if(!validKerfSupportPolicy(id.support_policy,id.gap_weight))
      return fail("invalid_support_policy");
    const auto join=kerfReentryJoin(id.support_policy);
    if(join.present && ((id.feature_id!="top_flange" && id.feature_id!="bottom_flange") ||
        !id.laser_complete || !id.process_complete || id.frames<3 ||
        !std::isfinite(id.feature_length_m) || id.feature_length_m<=0. ||
        (join.s1-join.s0)*id.feature_length_m>.021))
      return fail("invalid_reentry_join_scope");
    const auto bounds=[&](const auto& b){return kerfSupportBounds(id.support_policy,id.gap_weight,
        b.process_support,b.process_coverage,b.gap_support,b.gap_coverage,b.s0,b.s1);};
    const auto supported=[&](const auto& b){
      const bool pp=fraction(b.process_support),gg=fraction(b.gap_support);
      return fraction(b.process_coverage) && fraction(b.gap_coverage) &&
          (pp || (std::isnan(b.process_support) && b.process_coverage==0.)) &&
          (gg || (std::isnan(b.gap_support) && b.gap_coverage==0.)) &&
          (!pp || b.process_support<=b.process_coverage+1e-8) &&
          (!gg || b.gap_support<=b.gap_coverage+1e-8) &&
          (kerfGapLedPolicy(id.support_policy)?kerfQualifiedGap(b.gap_support,b.gap_coverage):
              bounds(b).lower>=id.acceptance_threshold-1e-9);
    };
    // Legacy UNKNOWN-only dispositions never hide measured negatives.
    // The separate bounded flange-edge disposition below is explicit.
    const auto excluded=[&](const auto& b){
      if(b.verdict!=b.UNKNOWN) return false;
      if(b.reason=="endpoint_unassessed_excluded") return !b.trace_located;
      // Gap-confirmed endpoints may be image-located. Missing P remains NaN;
      // neither bad process evidence nor incomplete gap evidence qualifies.
      return b.reason=="endpoint_gap_confirmed_process_unassessed" &&
          fraction(b.process_coverage) && b.process_coverage<=1e-9 &&
          (std::isnan(b.process_support) || b.process_support==0.) &&
          fraction(b.gap_support) && b.gap_support>=1.-1e-9 &&
          fraction(b.gap_coverage) && b.gap_coverage>=1.-1e-9;
    };
    const auto anchor=[&](const auto& b){return b.verdict==b.KERF && b.trace_located && supported(b);};
    const auto green_bin=[&](const auto& b){return b.verdict==b.KERF && supported(b);};
    std::set<size_t> flange_edge_bins;
    if(!kerfExtremityPolicy(id.support_policy) && (id.feature_id=="top_flange" || id.feature_id=="bottom_flange") &&
        id.laser_complete && id.process_complete && id.frames>=3) {
      for(bool reverse:{false,true}) {
        std::vector<size_t> pending;
        for(size_t k=0;k<id.bins.size();++k) {
          const size_t i=reverse?id.bins.size()-1-k:k;const auto& b=id.bins[i];
          if(green_bin(b)) {
            if(b.trace_located) {flange_edge_bins.insert(pending.begin(),pending.end());break;}
            continue;
          }
          const double distance=reverse?1.-b.s0:b.s1;
          if(b.reason=="flange_endpoint_unlocated_unassessed" && !b.trace_located &&
              (b.verdict==b.UNKNOWN || b.verdict==b.NO_SUPPORT) && distance<=.2+1e-10)
            pending.push_back(i);
          else break;
        }
      }
    }
    std::set<size_t> endpoint_bins;
    if(!kerfExtremityPolicy(id.support_policy) && id.laser_complete && id.process_complete && id.frames>=3) {
      size_t lo=0,hi=id.bins.size();
      while(lo<hi && excluded(id.bins[lo])) ++lo;
      if(lo<hi && anchor(id.bins[lo])) for(size_t i=0;i<lo;++i) endpoint_bins.insert(i);
      while(hi>lo && excluded(id.bins[hi-1])) --hi;
      if(hi>lo && anchor(id.bins[hi-1])) for(size_t i=hi;i<id.bins.size();++i) endpoint_bins.insert(i);
    }
    std::set<size_t> regional_endpoints;
    if(kerfExtremityPolicy(id.support_policy) && id.laser_complete && (id.process_complete || kerfGapLedPolicy(id.support_policy)) && id.frames>=3) {
      const bool interior_supported=std::any_of(id.bins.begin(),id.bins.end(),[&](const auto& b){
        return b.s0>=kerfEdgeFraction(id.support_policy)-1e-10 && b.s1<=1.-kerfEdgeFraction(id.support_policy)+1e-10 && validKerfSupportInterval(id.support_policy,b.s0,b.s1) && green_bin(b);
      });
      if(interior_supported) for(size_t i=0;i<id.bins.size();++i) {
        const auto& b=id.bins[i];
        if(b.verdict==b.UNKNOWN && (b.reason=="extremity_10pct_unknown_unassessed" || b.reason=="extremity_unknown_unassessed") && kerfExtremityInterval(b.s0,b.s1,kerfEdgeFraction(id.support_policy)))
          regional_endpoints.insert(i);
      }
    }
    double end=0;size_t bin_index=0;
    for(const auto& b:id.bins) {
      const auto index=bin_index++;
      Interval interval;interval.segment_id=id.feature_id;interval.s0=b.s0;interval.s1=b.s1;
      if(!validInterval(interval)||std::abs(b.s0-end)>1e-8 ||
         !fraction(b.process_coverage)||!fraction(b.gap_coverage) ||
         (b.verdict!=b.KERF && b.verdict!=b.NO_SUPPORT && b.verdict!=b.UNKNOWN))
        return fail("malformed_support_bin");
      if(!validKerfSupportInterval(id.support_policy,b.s0,b.s1)) return fail("support_bin_crosses_region_boundary");
      end=b.s1;++count;
      const bool pp=fraction(b.process_support),gg=fraction(b.gap_support);
      if((pp && b.process_support>b.process_coverage+1e-8) ||
         (gg && b.gap_support>b.gap_coverage+1e-8)) return fail("support_exceeds_coverage");
      const bool accepted=supported(b) && id.laser_complete;
      const bool rejected=kerfGapLedPolicy(id.support_policy)?
          kerfMeasuredNoGap(b.gap_support,b.gap_coverage):bounds(b).upper<id.acceptance_threshold-1e-9;
      if((kerfBasePolicy(id.support_policy)=="gap_weighted" || kerfExtremityPolicy(id.support_policy)) &&
          ((!pp && !(std::isnan(b.process_support) && b.process_coverage==0.)) ||
           (!gg && !(std::isnan(b.gap_support) && b.gap_coverage==0.)) ||
           !fraction(b.combined_support) || std::abs(b.combined_support-bounds(b).lower)>1e-8))
        return fail("weighted_support_score_mismatch");
      if(kerfGapLedPolicy(id.support_policy) && id.laser_complete &&
          b.verdict!=(accepted?b.KERF:rejected?b.NO_SUPPORT:b.UNKNOWN))
        return fail("gap_led_verdict_mismatch");
      // Keep the measured P/G and enum intact. Only the workflow disposition
      // changes: every bin not established as green becomes a candidate.
      if(accepted && b.verdict==b.KERF) {++green;if(b.reason=="flange_reentry_join_gap_confirmed")++join_supported;continue;}
      // Explicit flange-edge disposition preserves measured negatives; it does
      // not manufacture KERF evidence. Interior/located negatives never qualify.
      if(flange_edge_bins.count(index) && !accepted) {++unassessed;continue;}
      if((endpoint_bins.count(index) || regional_endpoints.count(index)) && !accepted && !rejected) {++unassessed;continue;}
      if(kerfGapLedPolicy(id.support_policy) && (!rejected || !id.laser_complete)) {
        v.measurements.push_back(interval);++unknown;continue;
      }
      v.residuals.push_back(interval);
      if(rejected && b.verdict==b.NO_SUPPORT) ++negative;else ++unknown;
    }
    // A missing feature/bin sequence is malformed evidence, not an unknown bin.
    if(id.bins.empty() || std::abs(end-1.)>1e-8) return fail("incomplete_support_bin_scope");
  }
  if(seen!=scope) return fail("missing_support_feature");
  v.status=!v.residuals.empty()?State::RECUT_REQUIRED:
      !v.measurements.empty()?State::INCONCLUSIVE:State::KERF_ACCEPTED;
  v.reason="operational_kerf_support: bins="+std::to_string(count)+" kerf_bins="+std::to_string(green)+
      " no_support_bins="+std::to_string(negative)+" unknown_bins="+std::to_string(unknown)+
      " reentry_gap_bins="+std::to_string(join_supported)+" unassessed_endpoint_bins="+std::to_string(unassessed)+" recut_bins="+std::to_string(v.residuals.size())+
      " measurement_bins="+std::to_string(v.measurements.size())+
      " policy=per_identification known_recuts_independent_of_pending_measurements=1 through_thickness=NOT_ASSESSED";
  return v;
}
// Pure evaluator: SUCCESS of a BT evaluator means evaluation ran, not separation.
// Verification requires complete interval coverage of EVERY original feature.
// A global average can never hide a short bridge or an unobserved gap.
inline Verdict evaluate(const Evidence& e, const State& s, const std::string& cut_id) {
  Verdict v;
  auto fraction=[](double x){ return std::isfinite(x) && x>=0 && x<=1; };
  const auto fail=[&](const std::string& reason){v.reason=reason;return v;};
  if(!geometryPermitted(s)) return fail("geometry_not_permitted: scene="+std::to_string(s.scene_valid)+
      " pose="+std::to_string(s.workpiece_pose_valid)+" supervision="+std::to_string(s.supervision_valid)+
      " imu="+std::to_string(s.imu_stable)+" motion_fault="+std::to_string(s.motion_fault_active)+
      " process_fault="+std::to_string(s.process_fault_active));
  if(!e.registration_valid) return fail("registration_invalid_or_acquisition_incomplete");
  if(cut_id.empty() || e.cut_id!=cut_id) return fail("cut_id_mismatch");
  if(e.geometry_version!=s.geometry_version) return fail("geometry_version_mismatch");
  if(e.pose_version!=s.pose_version) return fail("pose_version_mismatch");
  if(e.execution_version!=s.execution_version) return fail("execution_version_mismatch");
  if(e.required_segments.empty()) return fail("no_required_segments");
  if(e.use_kerf_support) return evaluateOperationalSupport(e);
  if(!fraction(e.observed_fraction) || !fraction(e.open_fraction) || !fraction(e.unknown_fraction))
    return fail("invalid_global_fractions");
  std::set<std::string> required(e.required_segments.begin(),e.required_segments.end());
  if (required.size()!=e.required_segments.size() || required.count("")) return fail("duplicate_or_empty_required_segment");
  std::map<std::string,std::vector<hb_robot_interfaces::msg::KerfSegmentEvidence>> bins;
  bool all_open=true;
  size_t incomplete=0,not_through=0,gaps=0,low_confidence=0;
  for (const auto& b:e.segments) {
    if (!validInterval(b.interval) || !required.count(b.interval.segment_id) ||
        !fraction(b.observed_fraction) || !fraction(b.open_fraction) ||
        !fraction(b.residual_fraction) || !fraction(b.confidence) ||
        b.open_fraction+b.residual_fraction > b.observed_fraction+1e-9)
      return fail("malformed_bin: feature="+b.interval.segment_id+" s0="+std::to_string(b.interval.s0));
    bins[b.interval.segment_id].push_back(b);
    if (b.residual_fraction>0 && b.confidence>=0.95) v.residuals.push_back(b.interval);
    if (!b.through_thickness_observed || b.observed_fraction<1-1e-9 ||
        b.open_fraction<1-1e-9 || b.residual_fraction>0 || b.confidence<0.95)
      {all_open=false;++incomplete;}
    not_through+=!b.through_thickness_observed;
    low_confidence+=b.confidence<0.95;
  }
  for (const auto& name:required) {
    auto& list=bins[name];
    std::sort(list.begin(),list.end(),[](const auto& a,const auto& b){return a.interval.s0<b.interval.s0;});
    double end=0;
    for (const auto& b:list) {
      // Overlapping bins are malformed: do not count duplicated views as coverage.
      if(b.interval.s0<end-1e-9) {Verdict invalid;invalid.reason="overlapping_evidence_bins: feature="+name;return invalid;}
      if(b.interval.s0>end+1e-9) {all_open=false;++gaps;}
      end=b.interval.s1;
    }
    if(end<1-1e-9) {all_open=false;++gaps;}
  }
  v.status=!v.residuals.empty()?State::RESIDUAL_MATERIAL:
    (all_open?State::VERIFIED:State::INCONCLUSIVE);
  v.reason=!v.residuals.empty()?"material_evidence_dominates":
      all_open?"all_required_intervals_open_with_thickness_evidence":"incomplete_open_evidence";
  v.reason+=": bins="+std::to_string(e.segments.size())+" residual_bins="+std::to_string(v.residuals.size())+
      " incomplete_bins="+std::to_string(incomplete)+" no_thickness_flag="+std::to_string(not_through)+
      " confidence_below_0.95="+std::to_string(low_confidence)+" coverage_gaps="+std::to_string(gaps);
  return v;
}
inline bool accepted(uint8_t status) {return status==State::VERIFIED || status==State::KERF_ACCEPTED;}
inline bool repairRequired(uint8_t status) {return status==State::RESIDUAL_MATERIAL || status==State::RECUT_REQUIRED;}
// Scope is supplied by the caller, never inferred from the returned evidence.
inline Verdict evaluateFeature(const Evidence& e, const State& s,
    const std::string& cut, const std::string& feature, uint64_t last_motion_epoch = 0) {
  if (feature.empty() || e.required_segments != std::vector<std::string>{feature}) {
    Verdict invalid;invalid.reason="required_feature_scope_mismatch";return invalid;
  }
  if(e.execution_version < last_motion_epoch) {
    Verdict invalid;invalid.reason="evidence_predates_last_motion";return invalid;
  }
  return evaluate(e, s, cut);
}

// Normalized feature coordinates. Preserve gaps; one resulting interval is
// submitted per action because CutProfile accepts one interval per feature.
inline std::vector<Interval> repairIntervals(std::vector<Interval> input,
    double margin = 0.0, double adjacency = 1e-9) {
  if (!std::isfinite(margin) || margin < 0 || margin > 0.02 ||
      !std::isfinite(adjacency) || adjacency < 0 || adjacency > 0.001)
    throw std::invalid_argument("Invalid normalized repair margin/tolerance");
  for (auto& i : input) {
    if (!validInterval(i)) throw std::invalid_argument("Invalid residual interval");
    i.s0 = std::max(0.0, i.s0 - margin); i.s1 = std::min(1.0, i.s1 + margin);
  }
  std::sort(input.begin(), input.end(), [](const auto& a, const auto& b) {
    return a.segment_id == b.segment_id ? a.s0 < b.s0 : a.segment_id < b.segment_id;
  });
  std::vector<Interval> result;
  for (const auto& i : input) {
    if (!result.empty() && result.back().segment_id == i.segment_id &&
        i.s0 <= result.back().s1 + adjacency) result.back().s1 = std::max(result.back().s1, i.s1);
    else result.push_back(i);
  }
  return result;
}

// Consolidation is a motion policy, not a change to measured bin evidence.
inline std::vector<Interval> consolidateRepairs(std::vector<Interval> input,
    double feature_length_m,double gap_m) {
  if(!std::isfinite(gap_m)||gap_m<0||gap_m>.02) throw std::invalid_argument("Invalid recut merge gap");
  input=repairIntervals(std::move(input));
  if(!std::isfinite(feature_length_m)||feature_length_m<=0||gap_m==0) return input;
  std::vector<Interval> out;
  for(const auto& i:input) {
    if(!out.empty()&&out.back().segment_id==i.segment_id&&
        (i.s0-out.back().s1)*feature_length_m<=gap_m+1e-9) out.back().s1=std::max(out.back().s1,i.s1);
    else out.push_back(i);
  }
  return out;
}

struct FeatureRecoveryState {
  std::string original_plan_id, recut_plan_id;
  uint64_t last_motion_epoch = 0;
  Evidence evidence;
  Verdict verdict;
  unsigned inspection_attempts = 0, recut_attempts = 0;
  bool original_executed = false, interrupted = false;
  bool localization_interrupted = false, localization_rejected = false;
  std::string localization_source_plan, local_context_id;
  Interval planned_interval;
  // Write ahead of submission: an uncertain result must never enable replay.
  std::vector<Interval> attempted;
  // One inspection seeds a finite residual sweep. These are pending attempts,
  // not accepted evidence; reinspection happens only after the sweep finishes.
  bool residual_batch_active = false;
  std::vector<Interval> residual_batch_pending, residual_batch_unresolved;
  // Immutable approval provenance for this batch; execution clears evidence.
  std::vector<Interval> residual_batch_sources;
  double residual_batch_feature_length_m = 0.;
  // Remove an attempted/rejected interval without throwing away its siblings.
  bool consumeResidual(bool unresolved) {
    const auto it=std::find_if(residual_batch_pending.begin(),residual_batch_pending.end(),[&](const auto& i) {
      return i.segment_id==planned_interval.segment_id && std::abs(i.s0-planned_interval.s0)<1e-9 &&
          std::abs(i.s1-planned_interval.s1)<1e-9;
    });
    if(!residual_batch_active || it==residual_batch_pending.end()) return false;
    if(unresolved) residual_batch_unresolved.push_back(*it);
    residual_batch_pending.erase(it);return true;
  }
  bool accepted(const State& s,const std::string& cut,const std::string& feature) const {
    return evidence.local_context_id==local_context_id && recovery::accepted(
        evaluateFeature(evidence,s,cut,feature,last_motion_epoch).status);
  }
  bool verified(const State& s, const std::string& cut, const std::string& feature) const {
    return evidence.local_context_id==local_context_id &&
        evaluateFeature(evidence, s, cut, feature, last_motion_epoch).status == State::VERIFIED;
  }
};
} // namespace hb_robot::recovery
