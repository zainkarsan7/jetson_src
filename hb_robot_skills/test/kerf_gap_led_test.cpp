#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_support_join.hpp"
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <fstream>
#include <iterator>
#include <cstring>
#include <cstdlib>
#include <limits>
namespace {
namespace r=hb_robot::recovery;
const double kMissing=std::numeric_limits<double>::quiet_NaN();
r::Evidence fixture() {
  r::Evidence e;e.cut_id="cut";e.use_kerf_support=true;e.required_segments={"bottom_flange"};
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="bottom_flange";id.source_plan_id="plan";id.source_execution_version=7;
  id.inspection_id=42;id.frames=8;id.laser_complete=true;id.process_complete=false;
  id.support_policy="gap_led_fraction_v1:0.1";id.feature_length_m=.08;id.gap_weight=.5;id.acceptance_threshold=.8;
  const double edges[]={0,.1,.25,.3,.9,1};
  for(int i=0;i<5;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=edges[i];b.s1=edges[i+1];
    b.process_support=kMissing;b.process_coverage=0;
    b.gap_support=i==0?kMissing:i==1?1.:i==2?kMissing:0.;b.gap_coverage=(i==0||i==2)?0.:1.;
    b.verdict=i==1?b.KERF:i>=3?b.NO_SUPPORT:b.UNKNOWN;
    b.reason=i==0?"extremity_unknown_unassessed":i==1?"qualified_laser_gap":i==2?"laser_evidence_unassessed":"measured_no_gap";
    b.combined_support=r::kerfSupportBounds(id.support_policy,id.gap_weight,b.process_support,b.process_coverage,b.gap_support,b.gap_coverage,b.s0,b.s1).lower;
    id.bins.push_back(b);
  }
  e.identifications={id};return e;
}
}
TEST(KerfGapLed, KnownNegativeReturnsDespiteUnassessedMiddleAndEnds) {
  auto e=fixture();auto v=r::evaluateOperationalSupport(e);
  EXPECT_EQ(v.status,r::State::RECUT_REQUIRED);
  auto recut=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(recut.size(),1u);
  EXPECT_DOUBLE_EQ(recut[0].s0,.3);EXPECT_DOUBLE_EQ(recut[0].s1,1.);
  auto pending=hb_robot_skills::kerfMeasurementIntervals(e);ASSERT_EQ(pending.size(),1u);
  EXPECT_DOUBLE_EQ(pending[0].s0,.25);EXPECT_DOUBLE_EQ(pending[0].s1,.3);
  EXPECT_FALSE(hb_robot_skills::kerfMeasurementBlocksRecut(e));
  EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(e));
  EXPECT_NE(v.reason.find("unassessed_endpoint_bins=1"),std::string::npos);
}
TEST(KerfGapLed, QualifiedGapDoesNotDependOnMissingOrBadProcess) {
  auto e=fixture();auto& id=e.identifications[0];
  for(auto& b:id.bins) {
    b.gap_support=b.gap_coverage=1.;b.verdict=b.KERF;b.reason="qualified_laser_gap";
    b.combined_support=r::kerfSupportBounds(id.support_policy,.5,b.process_support,0,1,1,b.s0,b.s1).lower;
  }
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
  for(auto& b:id.bins) {b.process_support=0.;b.process_coverage=1.;}
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::KERF_ACCEPTED);
}
TEST(KerfGapLed, PartialGapCoverageCannotClaimFullGapOrAutomaticRecut) {
  auto e=fixture();auto& id=e.identifications[0];auto& b=id.bins[1];
  b.gap_support=.99;b.gap_coverage=1.;b.verdict=b.UNKNOWN;b.combined_support=.495;
  auto v=r::evaluateOperationalSupport(e);
  EXPECT_EQ(v.status,r::State::RECUT_REQUIRED);
  EXPECT_EQ(hb_robot_skills::kerfRecutSummary(e),"bottom_flange[s0=0.300000,s1=1.000000]");
  EXPECT_FALSE(hb_robot_skills::kerfMeasurementIntervals(e).empty());
  b.verdict=b.KERF;
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::INVALID_OBSERVATION);
}
TEST(KerfGapLed, AllUnobservedIsPendingNotSuccessOrEntireFeatureRecut) {
  auto e=fixture();auto& id=e.identifications[0];
  for(auto& b:id.bins) {b.gap_support=kMissing;b.gap_coverage=0;b.combined_support=0;b.verdict=b.UNKNOWN;}
  EXPECT_EQ(r::evaluateOperationalSupport(e).status,r::State::INCONCLUSIVE);
  EXPECT_TRUE(hb_robot_skills::kerfRecutIntervals(e).empty());
  EXPECT_TRUE(hb_robot_skills::kerfMeasurementBlocksRecut(e));
  EXPECT_EQ(hb_robot_skills::kerfMeasurementSummary(e),"bottom_flange[s0=0.000000,s1=1.000000]");
}
TEST(KerfGapLed, MeasuredNegativeAtEdgeIsNeverExempted) {
  auto e=fixture();auto& b=e.identifications[0].bins[0];
  b.gap_support=0;b.gap_coverage=1;b.verdict=b.NO_SUPPORT;b.combined_support=0;
  auto intervals=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(intervals.size(),2u);
  EXPECT_DOUBLE_EQ(intervals[0].s0,0.);EXPECT_DOUBLE_EQ(intervals[0].s1,.1);
}
TEST(KerfGapLed, NoMotionAuthorizationOrRegistrationBypass) {
  auto e=fixture();r::State state;state.scene_valid=state.workpiece_pose_valid=state.supervision_valid=state.imu_stable=true;
  EXPECT_EQ(r::evaluate(e,state,"cut").status,r::State::INVALID_OBSERVATION);
  e.registration_valid=true;EXPECT_EQ(r::evaluate(e,state,"cut").status,r::State::RECUT_REQUIRED);
  state.imu_stable=false;EXPECT_EQ(r::evaluate(e,state,"cut").status,r::State::INVALID_OBSERVATION);
}
TEST(KerfGapLed, RecordedPythonEvidencePassesNativeBTInterpretation) {
  const char* file=std::getenv("GAP_LED_REPLAY_CDR");if(!file)GTEST_SKIP()<<"Recorded fixture not supplied";
  std::ifstream f(file,std::ios::binary);ASSERT_TRUE(f.good());
  std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(f)),{});ASSERT_FALSE(bytes.empty());
  rclcpp::SerializedMessage buffer(bytes.size());auto& raw=buffer.get_rcl_serialized_message();
  std::memcpy(raw.buffer,bytes.data(),bytes.size());raw.buffer_length=bytes.size();
  r::Evidence e;rclcpp::Serialization<r::Evidence> serializer;serializer.deserialize_message(&buffer,&e);
  auto v=r::evaluateOperationalSupport(e);ASSERT_EQ(v.status,r::State::RECUT_REQUIRED)<<v.reason;
  const auto recut=hb_robot_skills::kerfRecutIntervals(e);ASSERT_EQ(recut.size(),1u);
  EXPECT_NEAR(recut[0].s0,.245614035,1e-8);EXPECT_DOUBLE_EQ(recut[0].s1,1.);
  EXPECT_EQ(hb_robot_skills::kerfMeasurementSummary(e),"none");
  EXPECT_FALSE(hb_robot_skills::kerfMeasurementBlocksRecut(e));
  EXPECT_NE(v.reason.find("unassessed_endpoint_bins=4"),std::string::npos);
}
