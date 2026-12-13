#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_support_join.hpp"
#include <hb_robot_interfaces/recovery.hpp>
#include <limits>
namespace {
namespace r=hb_robot::recovery;
r::Evidence regionalFixture() {
  r::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"bottom_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="bottom_flange";id.inspection_id=42;id.frames=8;
  id.source_plan_id="local";id.source_execution_version=7;id.acceptance_threshold=.8;
  id.laser_complete=id.process_complete=true;id.support_policy="extremity_10_80_10";id.gap_weight=.5;
  id.feature_length_m=.074;
  const double boundaries[]={0.,.1,.9,1.};
  for(int i=0;i<3;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=boundaries[i];b.s1=boundaries[i+1];
    b.process_support=b.process_coverage=b.gap_support=b.gap_coverage=b.combined_support=1.;
    b.verdict=b.KERF;b.trace_located=true;id.bins.push_back(b);
  }
  e.identifications={id};return e;
}
}
TEST(KerfRegions, HalfWeightIsValidInProducerAndConsumer) {
  EXPECT_TRUE(r::validKerfSupportPolicy("gap_weighted",.5));
  EXPECT_TRUE(r::validKerfSupportPolicy("extremity_10_80_10",.5));
  auto e=regionalFixture();e.identifications[0].support_policy="gap_weighted";
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
}
TEST(KerfRegions, EndGapCanSupportButMiddleRequiresCombinedEvidence) {
  auto e=regionalFixture();auto& bins=e.identifications[0].bins;
  for(auto& b:bins) {b.process_support=0.;b.combined_support=r::kerfExtremityInterval(b.s0,b.s1)?.8:.5;}
  bins[1].verdict=bins[1].NO_SUPPORT;
  auto v=r::evaluateOperationalSupport(e);
  ASSERT_EQ(v.residuals.size(),1u);EXPECT_DOUBLE_EQ(v.residuals[0].s0,.1);EXPECT_DOUBLE_EQ(v.residuals[0].s1,.9);
}
TEST(KerfRegions, UnknownEndsAreGreyButInteriorUnknownCannotBeExempted) {
  auto e=regionalFixture();auto& bins=e.identifications[0].bins;
  for(int i:{0,2}) {auto& b=bins[i];b.gap_support=std::numeric_limits<double>::quiet_NaN();
    b.gap_coverage=0.;b.combined_support=.2;b.verdict=b.UNKNOWN;b.reason="extremity_10pct_unknown_unassessed";}
  auto v=r::evaluateOperationalSupport(e);EXPECT_EQ(v.status,r::State::KERF_ACCEPTED);
  EXPECT_NE(v.reason.find("unassessed_endpoint_bins=2"),std::string::npos);
  bins[1].gap_support=std::numeric_limits<double>::quiet_NaN();bins[1].gap_coverage=0.;
  bins[1].combined_support=.5;bins[1].verdict=bins[1].UNKNOWN;bins[1].reason="extremity_10pct_unknown_unassessed";
  EXPECT_EQ(r::evaluateOperationalSupport(e).residuals.size(),3u); // No supported interior anchor.
  auto incomplete=regionalFixture();auto& id=incomplete.identifications[0];id.process_complete=false;
  id.bins[0]=bins[0]; // Completion gate must still apply.
  EXPECT_FALSE(r::evaluateOperationalSupport(incomplete).residuals.empty());
}
TEST(KerfRegions, MeasuredNegativeEndCannotUseUnknownExemption) {
  auto e=regionalFixture();auto& b=e.identifications[0].bins[0];
  b.gap_support=0.;b.combined_support=.2;b.verdict=b.NO_SUPPORT;b.reason="extremity_10pct_unknown_unassessed";
  auto v=r::evaluateOperationalSupport(e);ASSERT_EQ(v.residuals.size(),1u);EXPECT_DOUBLE_EQ(v.residuals[0].s0,0.);
}
TEST(KerfRegions, BoundaryCrossingAndForgedScoreAreRejected) {
  auto e=regionalFixture();e.identifications[0].bins[0].s1=.2;e.identifications[0].bins[1].s0=.2;
  EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"support_bin_crosses_region_boundary");
  e=regionalFixture();auto& b=e.identifications[0].bins[0];b.process_support=0.;b.combined_support=.5;
  EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"weighted_support_score_mismatch");
}
TEST(KerfRegions, RecordedBottomFlangeMatchesPythonResiduals) {
  auto e=regionalFixture();auto& id=e.identifications[0];id.bins.clear();
#include "data/kerf_extremity_recorded_20261212.inc"
  auto v=r::evaluateOperationalSupport(e);EXPECT_EQ(v.status,r::State::RECUT_REQUIRED);
  const auto intervals=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(intervals.size(),2u);
  EXPECT_NEAR(intervals[0].s0,.10526315789473684,1e-8);
  EXPECT_NEAR(intervals[0].s1,.13157894736842105,1e-8);
  EXPECT_NEAR(intervals[1].s0,.6491228070175439,1e-8);
  EXPECT_NEAR(intervals[1].s1,.6578947368421053,1e-8);
}

TEST(KerfInboardRegions, ResolvedPolicyMatchesOriginal74mmFeatureAndRejectsForgery) {
  auto e=regionalFixture();auto& id=e.identifications[0];
  id.support_policy="extremity_fraction_v1:0.10810810810810811";
  const double f=8./74.;
  id.bins[0].s1=f;id.bins[1].s0=f;id.bins[1].s1=1-f;id.bins[2].s0=1-f;
  for(auto& b:id.bins) {b.process_support=0.;b.combined_support=r::kerfGapWeight(id.support_policy,.5,b.s0,b.s1);}
  id.bins[1].verdict=id.bins[1].NO_SUPPORT;
  auto v=r::evaluateOperationalSupport(e);ASSERT_EQ(v.residuals.size(),1u);
  EXPECT_NEAR(v.residuals[0].s0,f,1e-12);EXPECT_NEAR(v.residuals[0].s1,1-f,1e-12);
  id.bins[0].gap_support=std::numeric_limits<double>::quiet_NaN();id.bins[0].gap_coverage=0.;
  id.bins[0].combined_support=0.;id.bins[0].verdict=id.bins[0].UNKNOWN;id.bins[0].reason="extremity_unknown_unassessed";
  id.bins[1].process_support=id.bins[1].combined_support=1.;id.bins[1].verdict=id.bins[1].KERF;
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  id.bins[0].s1=.12;id.bins[1].s0=.12;
  EXPECT_EQ(r::evaluateOperationalSupport(e).reason,"support_bin_crosses_region_boundary");
}
TEST(KerfInboardRegions, InvalidFractionsCannotHideEvidence) {
  for(const auto* value:{"nan","inf","-0.1","0.5","0.6","0.1junk"," 0.1",""})
    EXPECT_FALSE(r::validKerfSupportPolicy(std::string("extremity_fraction_v1:")+value,.5));
  EXPECT_TRUE(r::validKerfSupportPolicy("extremity_fraction_v1:0",.5));
  EXPECT_DOUBLE_EQ(r::kerfGapWeight("extremity_fraction_v1:0",.5,0.,.1),.5);
}
