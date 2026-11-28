#include <gtest/gtest.h>
#include "hb_robot_awp/imu_settling.hpp"

using namespace awp_excitation;
static auto timeAt(double seconds) {
  return SampleClock::time_point{}+std::chrono::duration_cast<SampleClock::duration>(
      std::chrono::duration<double>(seconds));
}
static std::deque<ImuSample> window(double hz, bool vibrating=false) {
  std::deque<ImuSample> samples;
  const int count=static_cast<int>(2*hz);
  for(int i=0;i<=count;++i) {
    samples.push_back({timeAt(i/hz),{vibrating?(i%2?1.0:-1.0):0.0,0.0,9.81,0.01,0,0}});
  }
  return samples;
}
static SettlingPolicy toolPolicy() {return {0.5,1.0,30.0,0.2,0.025};}

TEST(ImuSettling, Nominal50AndLoaded40BothPassAtEveryPollPhase) {
  for(double hz:{40.0,50.0}) for(double phase:{0.0,0.005,0.020,0.024}) {
    const auto result=evaluateSettling(window(hz),toolPolicy(),timeAt(2+phase));
    EXPECT_TRUE(result.fresh);EXPECT_TRUE(result.settled)<<result.reason;
    EXPECT_NEAR(result.rate_hz,hz,1e-5);
  }
}
TEST(ImuSettling, MissingAndStaleCannotSettle) {
  EXPECT_FALSE(evaluateSettling({},toolPolicy(),timeAt(2)).fresh);
  const auto result=evaluateSettling(window(40),toolPolicy(),timeAt(2.51));
  EXPECT_FALSE(result.fresh);EXPECT_FALSE(result.settled);EXPECT_EQ(result.reason,"stale");
}
TEST(ImuSettling, FreshButUndersampledRequiresLongerOrDifferentConfiguration) {
  auto result=evaluateSettling(window(20),toolPolicy(),timeAt(2.01));
  EXPECT_TRUE(result.fresh);EXPECT_FALSE(result.settled);EXPECT_EQ(result.reason,"rate_below_minimum");
  auto policy=toolPolicy();policy.min_rate_hz=18;
  EXPECT_TRUE(evaluateSettling(window(20),policy,timeAt(2.01)).settled);
}
TEST(ImuSettling, QuietGravityAndConstantBiasAreRemovedButVibrationIsDetected) {
  EXPECT_TRUE(evaluateSettling(window(40),toolPolicy(),timeAt(2)).settled);
  const auto result=evaluateSettling(window(40,true),toolPolicy(),timeAt(2));
  EXPECT_FALSE(result.settled);EXPECT_EQ(result.reason,"not_settled");
  EXPECT_GT(result.accel_rms,0.9);
}
TEST(ImuSettling, DenseBurstDoesNotReplaceElapsedWindowCoverage) {
  std::deque<ImuSample> burst;
  for(int i=0;i<50;++i) burst.push_back({timeAt(1.9+i*0.002),{0,0,9.81,0,0,0}});
  const auto result=evaluateSettling(burst,toolPolicy(),timeAt(2));
  EXPECT_TRUE(result.fresh);EXPECT_FALSE(result.settled);EXPECT_EQ(result.reason,"window_incomplete");
}
TEST(ImuSettling, InteriorGapCannotBeHiddenByHighAverageRate) {
  auto samples=window(100);
  samples.erase(std::remove_if(samples.begin(),samples.end(),[](const auto& sample) {
    return sample.measured>timeAt(1.1) && sample.measured<timeAt(1.7);
  }),samples.end());
  const auto result=evaluateSettling(samples,toolPolicy(),timeAt(2));
  EXPECT_GT(result.rate_hz,30);EXPECT_FALSE(result.settled);EXPECT_EQ(result.reason,"gap_in_window");
}
TEST(ImuSettling, BriefDropoutHasGraceButNeverCountsAsFreshOrSettled) {
  auto policy=toolPolicy();policy.max_age_s=0.3;
  const auto samples=window(100);
  EXPECT_TRUE(withinDropoutGrace(samples,policy,timeAt(2.6),1.0));
  const auto stale=evaluateSettling(samples,policy,timeAt(2.6));
  EXPECT_FALSE(stale.fresh);EXPECT_FALSE(stale.settled);
  EXPECT_FALSE(withinDropoutGrace(samples,policy,timeAt(3.31),1.0));
  EXPECT_FALSE(withinDropoutGrace(samples,policy,timeAt(2.31),0.0));
  EXPECT_FALSE(withinDropoutGrace({},policy,timeAt(2),1.0));
  EXPECT_FALSE(withinDropoutGrace(samples,policy,timeAt(1.9),1.0));
}
TEST(ImuSettling, RecoveredStreamNeedsAFreshQuietWindowAfterDropout) {
  auto policy=toolPolicy();policy.max_age_s=0.3;
  auto samples=window(100);
  samples.push_back({timeAt(2.6),{0,0,9.81,0.01,0,0}});
  EXPECT_TRUE(withinDropoutGrace(samples,policy,timeAt(2.61),1.0));
  EXPECT_FALSE(evaluateSettling(samples,policy,timeAt(2.61)).settled);
  for(int i=1;i<=101;++i) samples.push_back({timeAt(2.6+i/100.0),{0,0,9.81,0.01,0,0}});
  EXPECT_TRUE(evaluateSettling(samples,policy,timeAt(3.61)).settled);
}
