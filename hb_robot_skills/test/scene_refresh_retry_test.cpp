#include <gtest/gtest.h>
#include "hb_robot_skills/scene_refresh_retry.hpp"
#include <string>
#include <vector>

using namespace hb_robot_skills;
using namespace std::chrono_literals;

TEST(SceneRefreshRetry, TransientMissesKeepOneCapturedMeasurement) {
  const std::string captured_context="same_eight_frames";
  int requests=0, waits=0;
  std::vector<std::string> stages;
  auto result=retrySceneRefresh({},[&] { ++requests; return requests==3; },
      [&] { EXPECT_EQ(captured_context,"same_eight_frames"); },
      [&](auto delay) { EXPECT_EQ(delay,250ms); ++waits; },
      [&](const char* stage,int) { stages.emplace_back(stage); });
  EXPECT_TRUE(result.confirmed); EXPECT_EQ(result.attempts,3);
  EXPECT_EQ(requests,3); EXPECT_EQ(waits,2); EXPECT_EQ(stages.back(),"confirmed");
}

TEST(SceneRefreshRetry, ExhaustionIsBoundedAndDoesNotUseStaleScene) {
  int requests=0, waits=0;
  auto result=retrySceneRefresh({},[&] { ++requests; return false; },[] {},
      [&](auto) { ++waits; },[](const char*,int) {});
  EXPECT_FALSE(result.confirmed); EXPECT_EQ(requests,3); EXPECT_EQ(waits,2);
}

TEST(SceneRefreshRetry, FirstSuccessDoesNotRetry) {
  int requests=0;
  auto result=retrySceneRefresh({},[&] { ++requests; return true; },[] {},
      [](auto) { FAIL()<<"Unexpected retry wait"; },[](const char*,int) {});
  EXPECT_TRUE(result.confirmed); EXPECT_EQ(requests,1);
}

TEST(SceneRefreshRetry, CancelBeforeRequestPreventsDispatch) {
  int requests=0;
  EXPECT_THROW(retrySceneRefresh({},[&] { ++requests; return true; },
      [] { throw std::runtime_error("canceled"); },[](auto) {},[](const char*,int) {}),std::runtime_error);
  EXPECT_EQ(requests,0);
}

TEST(SceneRefreshRetry, ChangedIdentityOrMotionDuringSuccessfulReplyInvalidatesIt) {
  for(const char* reason:{"scene_changed","platform_moved","continuity_lost","canceled"}) {
    bool changed=false;int requests=0;
    EXPECT_THROW(retrySceneRefresh({},[&] { ++requests;changed=true;return true; },
        [&] { if(changed) throw std::runtime_error(reason); },[](auto) {},[](const char*,int) {}),std::runtime_error);
    EXPECT_EQ(requests,1);
  }
}

TEST(SceneRefreshRetry, StopDuringBackoffPreventsNextRequest) {
  bool stopped=false;int requests=0;
  EXPECT_THROW(retrySceneRefresh({},[&] { ++requests;return false; },
      [&] { if(stopped) throw std::runtime_error("stop"); },
      [&](auto) { stopped=true; },[](const char*,int) {}),std::runtime_error);
  EXPECT_EQ(requests,1);
}

TEST(SceneRefreshRetry, RequestExceptionsAreNotTransportTimeoutRetries) {
  int requests=0;
  EXPECT_THROW(retrySceneRefresh({},[&]() -> bool { ++requests;throw std::logic_error("bad scene"); },
      [] {},[](auto) {},[](const char*,int) {}),std::logic_error);
  EXPECT_EQ(requests,1);
}

TEST(SceneRefreshRetry, InvalidPolicyCannotDispatch) {
  for(const auto policy:{SceneRefreshPolicy{0,250ms},SceneRefreshPolicy{11,250ms},
                        SceneRefreshPolicy{3,-1ms},SceneRefreshPolicy{3,2001ms}})
    EXPECT_THROW(retrySceneRefresh(policy,[] { ADD_FAILURE();return true; },[] {},
        [](auto) {},[](const char*,int) {}),std::invalid_argument);
}
