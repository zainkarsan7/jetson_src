#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_support_join.hpp"
#include <hb_robot_interfaces/recovery.hpp>
#include <limits>
TEST(KerfReturn, FlangeUnlocatedEdgeDispositionPreservesInteriorRecuts) {
  namespace r=hb_robot::recovery;
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"top_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="top_flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;
  for(int i=0;i<40;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/40.;b.s1=(i+1)/40.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;
    b.trace_located=i>=6;
    if(i==0||i==1||i==4||i==20) {
      b.verdict=b.NO_SUPPORT;b.process_support=0;b.trace_located=false;
      b.reason="flange_endpoint_unlocated_unassessed";
    }
    id.bins.push_back(b);
  }
  e.identifications={id};auto intervals=hb_robot_skills::kerfRecutIntervals(e);
  ASSERT_EQ(intervals.size(),1u);EXPECT_DOUBLE_EQ(intervals[0].s0,.5);EXPECT_DOUBLE_EQ(intervals[0].s1,.525);
  EXPECT_NE(r::evaluateOperationalSupport(e).reason.find("unassessed_endpoint_bins=3"),std::string::npos);
  e.identifications[0].bins[4].trace_located=true; // A located negative blocks the prefix exception.
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),3u);
  e.identifications[0]=id;e.identifications[0].process_complete=false;
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),3u);
  e.identifications[0]=id;e.required_segments={"left_web"};e.identifications[0].feature_id="left_web";
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),3u);
}
TEST(KerfReturn, CompleteGapWithMissingProcessEndpointDoesNotTriggerRecut) {
  namespace r=hb_robot::recovery;
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"top_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="top_flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;
  // Actual recorded terminal intervals: the first UNKNOWN is image-located.
  const double bounds[]={0,.939523111,.947368421,.973684211,1};
  for(int i=0;i<4;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=bounds[i];b.s1=bounds[i+1];
    b.gap_coverage=b.gap_support=1;b.trace_located=i<2;
    b.process_coverage=i==0?1:0;
    b.process_support=i==0?1:std::numeric_limits<double>::quiet_NaN();
    b.verdict=i==0?b.KERF:b.UNKNOWN;
    b.reason=i==0?"process_and_gap_supported":"endpoint_gap_confirmed_process_unassessed";
    id.bins.push_back(b);
  }
  e.identifications={id};
  EXPECT_TRUE(hb_robot_skills::kerfRecutIntervals(e).empty());
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  EXPECT_NE(r::evaluateOperationalSupport(e).reason.find("unassessed_endpoint_bins=3"),std::string::npos);
  auto& bins=e.identifications[0].bins;
  const auto saved=bins;
  bins.back().process_coverage=1;bins.back().process_support=0;bins.back().verdict=bins.back().NO_SUPPORT;
  EXPECT_FALSE(hb_robot_skills::kerfRecutIntervals(e).empty());
  bins=saved;bins.back().gap_support=bins.back().gap_coverage=2./3.;
  EXPECT_FALSE(hb_robot_skills::kerfRecutIntervals(e).empty());
  bins=saved;bins.back().gap_support=0;
  EXPECT_FALSE(hb_robot_skills::kerfRecutIntervals(e).empty());
  bins=saved;e.identifications[0].process_complete=false;
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),1u);
  e.identifications[0].process_complete=true;
  // The same reason on an interior UNKNOWN must not exclude it.
  bins.back().verdict=bins.back().KERF;bins.back().trace_located=true;
  bins.back().process_support=bins.back().process_coverage=1;
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),1u);
}
TEST(KerfReturn, EndpointExclusionIsSharedWithBTButNeverHidesInteriorOrNegativeEvidence) {
  namespace r=hb_robot::recovery;
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id="cut";id.feature_id="flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;
  for(int i=0;i<40;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/40.;b.s1=(i+1)/40.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;b.trace_located=true;
    if(i==0 || i==39) {
      b.verdict=b.UNKNOWN;b.trace_located=false;b.gap_coverage=b.gap_support=2./3.;
      b.reason="endpoint_unassessed_excluded";
    }
    id.bins.push_back(b);
  }
  e.identifications={id};EXPECT_TRUE(hb_robot_skills::kerfRecutIntervals(e).empty());
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  EXPECT_NE(r::evaluateOperationalSupport(e).reason.find("unassessed_endpoint_bins=2"),std::string::npos);
  auto& bins=e.identifications[0].bins;
  bins[20].verdict=bins[20].UNKNOWN;bins[20].trace_located=false;
  bins[20].gap_coverage=bins[20].gap_support=2./3.;bins[20].reason="endpoint_unassessed_excluded";
  auto residual=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(residual.size(),1u);
  EXPECT_DOUBLE_EQ(residual[0].s0,.5);EXPECT_DOUBLE_EQ(residual[0].s1,.525);
  bins[0].gap_coverage=1;bins[0].gap_support=0; // False exclusion cannot hide known absence.
  residual=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(residual.size(),2u);
  EXPECT_DOUBLE_EQ(residual[0].s0,0);
  e.identifications[0].process_complete=false;
  EXPECT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),3u);
}
TEST(KerfReturn, PartialBackcutKeepsSupportedSubintervalAndBothUncutTails) {
  hb_robot::recovery::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"top_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="top_flange";id.inspection_id=42;id.frames=3;
  id.source_plan_id="recut";id.source_execution_version=7;id.acceptance_threshold=.8;id.laser_complete=true;
  const double bounds[]={0,.0005/.074,.003/.074,1};
  for(int i=0;i<3;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=bounds[i];b.s1=bounds[i+1];
    b.process_coverage=b.gap_coverage=b.gap_support=1;
    b.process_support=i==1?1:0;b.verdict=i==1?b.KERF:b.NO_SUPPORT;id.bins.push_back(b);
  }
  e.identifications={id};auto residual=hb_robot_skills::kerfRecutIntervals(e);
  ASSERT_EQ(residual.size(),2u);
  EXPECT_DOUBLE_EQ(residual[0].s0,0);EXPECT_DOUBLE_EQ(residual[0].s1,bounds[1]);
  EXPECT_DOUBLE_EQ(residual[1].s0,bounds[2]);EXPECT_DOUBLE_EQ(residual[1].s1,1);
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
}
TEST(KerfReturn, StationDecisionMatchesRecutEvaluatorWithoutAuthorizingMotion) {
  namespace recovery=hb_robot::recovery;
  recovery::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"web"};
  e.geometry_version=2;e.pose_version=3;e.execution_version=7;e.registration_valid=true;
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id="cut";id.feature_id="web";id.geometry_version=2;id.pose_version=3;
  id.inspection_id=42;id.frames=8;id.source_plan_id="local";id.source_execution_version=7;
  id.acceptance_threshold=.8;id.laser_complete=true;
  hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=0;b.s1=1;
  b.process_coverage=b.gap_coverage=1;b.process_support=0;b.gap_support=1;b.verdict=b.NO_SUPPORT;
  id.bins={b};e.identifications={id};
  recovery::State state;state.geometry_version=2;state.pose_version=3;state.execution_version=7;
  state.supervision_valid=state.imu_stable=state.scene_valid=state.workpiece_pose_valid=true;
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
  EXPECT_TRUE(recovery::repairRequired(recovery::evaluate(e,state,"cut").status));
  e.identifications[0].bins[0].process_coverage=0;
  e.identifications[0].bins[0].verdict=b.UNKNOWN;
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
  EXPECT_EQ(recovery::evaluate(e,state,"cut").status,recovery::State::RECUT_REQUIRED);
  EXPECT_EQ(hb_robot_skills::kerfRecutSummary(e),"web[s0=0.000000,s1=1.000000]");
  e.identifications[0].bins[0].process_coverage=1;e.identifications[0].bins[0].process_support=1;
  e.identifications[0].bins[0].verdict=b.KERF;
  EXPECT_FALSE(hb_robot_skills::kerfStationRecutRequired(e));
  e.identifications[0].bins[0]=b;e.identifications[0].feature_id="old_flange";
  EXPECT_FALSE(hb_robot_skills::kerfStationRecutRequired(e));
}
TEST(KerfReturn, ReplaysBothRecordedInspectionsAndKeepsGreenGaps) {
  hb_robot::recovery::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"top_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="top_flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;id.laser_complete=true;
  for(int i=0;i<38;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/38.;b.s1=(i+1)/38.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;
    if(i==22 || i==23) {b.gap_coverage=b.gap_support=2./3.;b.verdict=b.UNKNOWN;}
    id.bins.push_back(b);
  }
  e.identifications={id};auto intervals=hb_robot_skills::kerfRecutIntervals(e);
  ASSERT_EQ(intervals.size(),1u);EXPECT_DOUBLE_EQ(intervals[0].s0,22./38.);EXPECT_DOUBLE_EQ(intervals[0].s1,24./38.);
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
  auto& bins=e.identifications[0].bins;
  bins[23].gap_coverage=bins[23].gap_support=1;bins[23].verdict=bins[23].KERF;
  bins[22].gap_coverage=1;bins[22].verdict=bins[22].NO_SUPPORT;
  for(int i:{3,12,17}) {bins[i].gap_coverage=bins[i].gap_support=2./3.;bins[i].verdict=bins[i].UNKNOWN;}
  intervals=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(intervals.size(),4u);
  const int indices[]={3,12,17,22};
  for(size_t i=0;i<4;++i) {EXPECT_DOUBLE_EQ(intervals[i].s0,indices[i]/38.);EXPECT_DOUBLE_EQ(intervals[i].s1,(indices[i]+1)/38.);}
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
  bins.pop_back(); // A truncated result is not equivalent to a measured UNKNOWN bin.
  EXPECT_FALSE(hb_robot_skills::kerfStationRecutRequired(e));
}
TEST(KerfJoin, RequiresExactExposureAndScopeButDoesNotErasePartialPG) {
  hb_robot_interfaces::msg::KerfObservation ob;
  ob.inspection_id=42;ob.cut_id="cut";ob.feature_name="web";ob.source_plan_id="local_plan";
  ob.source_execution_version=7;ob.geometry_version=2;ob.pose_version=3;ob.local_context.context_id="local";
  ob.header.frame_id="world";ob.header.stamp.sec=100;
  hb_robot_interfaces::msg::KerfIdentification id;
  id.inspection_id=ob.inspection_id;id.cut_id=ob.cut_id;id.feature_id=ob.feature_name;
  id.source_plan_id=ob.source_plan_id;id.source_execution_version=ob.source_execution_version;
  id.geometry_version=ob.geometry_version;id.pose_version=ob.pose_version;id.local_context_id="local";
  id.header=ob.header;id.frames=1;id.bins.emplace_back();
  EXPECT_TRUE(hb_robot_skills::kerfObservationProcessed(id,ob));
  ++id.header.stamp.nanosec;EXPECT_FALSE(hb_robot_skills::kerfObservationProcessed(id,ob));
  id.header=ob.header;id.source_execution_version=8;
  EXPECT_EQ(hb_robot_skills::kerfSupportMismatch(id,ob),"source_execution_version");
  id.source_execution_version=7;id.local_context_id="other";
  EXPECT_EQ(hb_robot_skills::kerfSupportMismatch(id,ob),"local_context_id");
  id.local_context_id="local";id.frames=0;
  EXPECT_EQ(hb_robot_skills::kerfSupportMismatch(id,ob),"no_processed_frames");
  id.bins.clear();id.identification="FRAME_REJECTED";
  EXPECT_TRUE(hb_robot_skills::kerfObservationRejected(id,ob));
  EXPECT_FALSE(hb_robot_skills::kerfObservationProcessed(id,ob));
  ++id.header.stamp.nanosec;EXPECT_FALSE(hb_robot_skills::kerfObservationRejected(id,ob));
  id.header=ob.header;id.pose_version=999;EXPECT_FALSE(hb_robot_skills::kerfObservationRejected(id,ob));
}

TEST(KerfMeasurements, MissingCoverageRequestsMeasurementWhileKnownNegativeRemainsRecut) {
  namespace r=hb_robot::recovery;
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"web"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="web";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;
  for(int i=0;i<4;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/4.;b.s1=(i+1)/4.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;
    if(i==1) {b.verdict=b.UNKNOWN;b.gap_support=b.gap_coverage=2./3.;}
    if(i==2) {b.verdict=b.NO_SUPPORT;b.gap_support=0;}
    if(i==3) {b.verdict=b.UNKNOWN;b.process_support=b.process_coverage=.5;}
    id.bins.push_back(b);
  }
  e.identifications={id};
  auto pending=hb_robot_skills::kerfMeasurementIntervals(e);
  ASSERT_EQ(pending.size(),2u);EXPECT_DOUBLE_EQ(pending[0].s0,.25);EXPECT_DOUBLE_EQ(pending[0].s1,.5);
  EXPECT_DOUBLE_EQ(pending[1].s0,.75);
  pending=hb_robot_skills::kerfMeasurementIntervals(e,true);
  ASSERT_EQ(pending.size(),1u);EXPECT_DOUBLE_EQ(pending[0].s0,.25);
  EXPECT_EQ(hb_robot_skills::kerfMeasurementSummary(e),"web[s0=0.250000,s1=0.500000]; web[s0=0.750000,s1=1.000000]");
  // Fully measured negative never asks for another sweep.
  e.identifications[0].bins[1].gap_coverage=1;e.identifications[0].bins[1].gap_support=0;
  e.identifications[0].bins[1].verdict=hb_robot_interfaces::msg::KerfIdentificationBin::NO_SUPPORT;
  EXPECT_TRUE(hb_robot_skills::kerfMeasurementIntervals(e,true).empty());
}
TEST(KerfMeasurements, ExistingUnassessedEndpointExclusionDoesNotRequestExtraSweep) {
  namespace r=hb_robot::recovery;
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"top_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="top_flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;
  for(int i=0;i<4;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/4.;b.s1=(i+1)/4.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;b.trace_located=true;
    if(i==3) {b.verdict=b.UNKNOWN;b.gap_coverage=b.gap_support=2./3.;b.trace_located=false;b.reason="endpoint_unassessed_excluded";}
    id.bins.push_back(b);
  }
  e.identifications={id};EXPECT_TRUE(hb_robot_skills::kerfMeasurementIntervals(e).empty());
}
