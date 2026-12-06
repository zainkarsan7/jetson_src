#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_process_recorder.hpp"
using namespace hb_robot_skills;
TEST(KerfProcessRecorder, FailedSearchDoesNotInventAnArmCut) {
  KerfProcessRecorder r({},[]{return KerfProcessRecorder::Sample{};});
  EXPECT_FALSE(r.finish().arm_cut_requested);EXPECT_TRUE(r.finish().samples.empty());
}
TEST(KerfProcessRecorder, CapturesPassivelyAndStopsPromptly) {
  KerfProcessRecorder::History h;h.plan_id="actual_local_plan";
  KerfProcessRecorder r(h,[]{KerfProcessRecorder::Sample s;s.transfer=true;return s;});
  r.start();r.markDispatched();std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const auto start=std::chrono::steady_clock::now();const auto& result=r.finish();
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),.1);
  EXPECT_TRUE(result.arm_cut_requested);EXPECT_EQ(result.plan_id,"actual_local_plan");
  ASSERT_GE(result.samples.size(),1u);EXPECT_LE(result.samples.size(),3u);EXPECT_TRUE(result.samples[0].transfer);
}
TEST(KerfProcessRecorder, FailedDiagnosticGetterDoesNotPropagateToMotion) {
  KerfProcessRecorder r({},[]()->KerfProcessRecorder::Sample{throw std::runtime_error("No state");});
  r.start();std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_TRUE(r.finish().truncated);EXPECT_TRUE(r.finish().samples.empty());
}
