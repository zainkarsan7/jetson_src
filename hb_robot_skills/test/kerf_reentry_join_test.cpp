#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_support_join.hpp"
#include <limits>
namespace r=hb_robot::recovery;
namespace {
r::Evidence joined() {
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"bottom_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;id.cut_id=e.cut_id;id.feature_id="bottom_flange";
  id.inspection_id=42;id.frames=8;id.source_plan_id="local";id.source_execution_version=7;
  id.laser_complete=id.process_complete=true;id.acceptance_threshold=.8;id.gap_weight=.5;id.feature_length_m=.08;
  id.support_policy="extremity_fraction_v1:0.1;reentry_join_v1:0.1:0.1125";
  const double edges[]={0,.1,.1125,.5,.6,.9,1};
  for(int i=0;i<6;++i) {hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=edges[i];b.s1=edges[i+1];
    b.process_support=b.process_coverage=b.gap_support=b.gap_coverage=b.combined_support=1.;b.verdict=b.KERF;
    if(i==1) {b.process_support=std::numeric_limits<double>::quiet_NaN();b.process_coverage=0.;b.reason="flange_reentry_join_gap_confirmed";}
    id.bins.push_back(b);
  }
  e.identifications={id};return e;
}
}
TEST(KerfReentry, JoinedGapDoesNotRequestInspectionOrRecut) {
  auto e=joined();EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  EXPECT_TRUE(hb_robot_skills::kerfRecutIntervals(e).empty());EXPECT_TRUE(hb_robot_skills::kerfMeasurementIntervals(e).empty());
  EXPECT_FALSE(hb_robot_skills::kerfStationRecutRequired(e));
  EXPECT_NE(r::evaluateOperationalSupport(e).reason.find("reentry_gap_bins=1"),std::string::npos);
}
TEST(KerfReentry, SparseOrNegativeGapAndKnownBadProcessRemainActionable) {
  for(int mode=0;mode<3;++mode) {auto e=joined();auto& b=e.identifications[0].bins[1];
    if(mode==0) {b.gap_support=std::numeric_limits<double>::quiet_NaN();b.gap_coverage=0.;b.combined_support=0.;b.verdict=b.UNKNOWN;}
    if(mode==1) {b.gap_support=0.;b.combined_support=0.;b.verdict=b.NO_SUPPORT;}
    if(mode==2) {b.process_support=0.;b.process_coverage=1.;b.combined_support=.5;b.verdict=b.NO_SUPPORT;}
    ASSERT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),1u);
    EXPECT_EQ(hb_robot_skills::kerfMeasurementIntervals(e).size(),mode==0?1u:0u);
  }
}
TEST(KerfReentry, InteriorUnknownAndBridgeAreUnaffected) {
  auto e=joined();auto& b=e.identifications[0].bins[3];b.process_support=std::numeric_limits<double>::quiet_NaN();
  b.process_coverage=0.;b.combined_support=.5;b.verdict=b.UNKNOWN;
  auto pending=hb_robot_skills::kerfMeasurementIntervals(e);ASSERT_EQ(pending.size(),1u);EXPECT_DOUBLE_EQ(pending[0].s0,.5);
  b.process_support=b.process_coverage=1.;b.gap_support=0.;b.verdict=b.NO_SUPPORT;
  EXPECT_TRUE(hb_robot_skills::kerfMeasurementIntervals(e).empty());ASSERT_EQ(hb_robot_skills::kerfRecutIntervals(e).size(),1u);
}
TEST(KerfReentry, ScopeScoreAndBoundaryChecksRemain) {
  auto e=joined();e.identifications[0].feature_id="right_web";e.required_segments={"right_web"};
  EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"invalid_reentry_join_scope");
  e=joined();e.identifications[0].process_complete=false;EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"invalid_reentry_join_scope");
  e=joined();e.identifications[0].bins[1].gap_support=0.;EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"weighted_support_score_mismatch");
  e=joined();e.identifications[0].bins[1].s1=.12;e.identifications[0].bins[2].s0=.12;
  EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"support_bin_crosses_region_boundary");
  for(const char* p:{"gap_weighted;reentry_join_v1:nan:.2","gap_weighted;reentry_join_v1:.1:.2:3","minimum;reentry_join_v1:.1:.2"})
    EXPECT_FALSE(r::validKerfSupportPolicy(p,.5));
}

TEST(KerfReentry, RecordedBottomFlangeCompletesWithoutMeasurementLoop) {
  auto e=joined();
#include "data/kerf_reentry_recorded_20261213.inc"
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  EXPECT_TRUE(hb_robot_skills::kerfRecutIntervals(e).empty());
  EXPECT_TRUE(hb_robot_skills::kerfMeasurementIntervals(e).empty());
}
