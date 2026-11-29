#include <gtest/gtest.h>
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"
#include "hb_robot_skills/platform_supervision_client.hpp"
#include "hb_robot_skills/stationary_platform_guard.hpp"
#include <std_msgs/msg/u_int64.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

using namespace std::chrono_literals;

namespace {
using History = hb_robot_skills::StationaryPlatformHistory;
using Retry = hb_robot_skills::StationaryMeasurementRetry;
using Invalidated = hb_robot_skills::StationaryMeasurementInvalidated;
History::Message stablePlatform() {
  History::Message message;
  message.state=History::Message::STABLE;
  message.supervision_valid=true;message.imu_stable=true;
  message.mpu6050.valid=true;message.mpu6050.stable=true;
  message.mpu6050_2.valid=true;message.mpu6050_2.stable=true;
  return message;
}
}

TEST(StationaryPlatform, MissingOrStaleFeedbackRequestsRetryInsteadOfMotionInvalidation) {
  History history;const auto at=History::Clock::time_point{};
  EXPECT_THROW(History::check({},history.snapshot(at),"acquisition"),Retry);
  history.observe(stablePlatform(),at);
  const auto token=history.snapshot(at).token;
  EXPECT_NO_THROW(History::check(token,history.snapshot(at+750ms),"depth_offset"));
  EXPECT_THROW(History::check(token,history.snapshot(at+751ms),"depth_offset"),Retry);
}

TEST(StationaryPlatform, GapDuringExpensiveProcessingCannotBeHiddenByFreshStableMessage) {
  History history;const auto at=History::Clock::time_point{};
  history.observe(stablePlatform(),at);const auto token=history.snapshot(at).token;
  history.observe(stablePlatform(),at+1150ms);
  const auto restored=history.snapshot(at+1151ms);
  ASSERT_TRUE(restored.stable);
  EXPECT_THROW(History::check(token,restored,"local_handoff"),Retry);
  EXPECT_EQ(restored.token.motion,token.motion);
  // Only a new acquisition may adopt this continuity epoch.
  EXPECT_NO_THROW(History::check(restored.token,restored,"new_acquisition"));
}

TEST(StationaryPlatform, MissingImuSamplesRequireReacquisitionWithoutClaimingMovement) {
  History history;const auto at=History::Clock::time_point{};
  auto message=stablePlatform();history.observe(message,at);
  const auto token=history.snapshot(at).token;
  message.mpu6050.valid=false;message.mpu6050.stable=false;
  message.mpu6050_2.valid=false;message.mpu6050_2.stable=false;
  message.state=History::Message::UNTRUSTED;message.supervision_valid=false;message.imu_stable=false;
  history.observe(message,at+50ms);history.observe(stablePlatform(),at+100ms);
  const auto restored=history.snapshot(at+101ms);
  EXPECT_EQ(restored.token.motion,token.motion);
  EXPECT_THROW(History::check(token,restored,"depth_offset"),Retry);
}

TEST(StationaryPlatform, HardMotionStaysLatchedAfterStableFeedbackAndGapRetry) {
  History history;const auto at=History::Clock::time_point{};
  history.observe(stablePlatform(),at);auto token=history.snapshot(at).token;
  auto moved=stablePlatform();moved.hard_motion_detected=true;moved.reason="physical movement";
  history.observe(moved,at+20ms);history.observe(stablePlatform(),at+40ms);
  auto restored=history.snapshot(at+41ms);
  ASSERT_TRUE(restored.stable);
  EXPECT_THROW(History::check(token,restored,"measurement_complete"),Invalidated);
  token.continuity=restored.token.continuity; // A retry may never reset the motion epoch.
  EXPECT_THROW(History::check(token,restored,"stationary_wait"),Invalidated);
  EXPECT_EQ(restored.motion_reason,"physical movement");
}

TEST(StationaryPlatform, ValidUnstableChannelInvalidatesEvenIfAuthorizationIsPreserved) {
  History history;const auto at=History::Clock::time_point{};
  history.observe(stablePlatform(),at);const auto token=history.snapshot(at).token;
  auto moved=stablePlatform();moved.mpu6050.stable=false;
  history.observe(moved,at+20ms);history.observe(stablePlatform(),at+40ms);
  EXPECT_THROW(History::check(token,history.snapshot(at+41ms),"cloud_crop"),Invalidated);
}

TEST(StationaryPlatform, RegularUpdatesDoNotInvalidateLargeStationaryComputation) {
  History history;const auto at=History::Clock::time_point{};
  history.observe(stablePlatform(),at);const auto token=history.snapshot(at).token;
  for(int tick=1;tick<=100;++tick) history.observe(stablePlatform(),at+tick*50ms);
  EXPECT_NO_THROW(History::check(token,history.snapshot(at+5001ms),"depth_offset"));
}

class InspectCutRuntime : public ::testing::Test {
protected:
  void SetUp() override {
    context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init; init.set_domain_id(217);
    rclcpp::init(0, nullptr, init);
    context->init(0, nullptr, init);
  }
  void TearDown() override {
    context->shutdown("test complete");
    rclcpp::shutdown();
  }
  rclcpp::NodeOptions options() const {
    rclcpp::NodeOptions result;
    result.context(context).use_global_arguments(false).enable_rosout(false);
    return result;
  }
  rclcpp::Context::SharedPtr context;
};

TEST_F(InspectCutRuntime, ImportsLaunchPipelineWithoutOverwritingDeclaredParameters) {
  auto configured = options();
  configured.parameter_overrides({
      rclcpp::Parameter("pilz_industrial_motion_planner.planning_plugin", "pilz_industrial_motion_planner/CommandPlanner"),
      rclcpp::Parameter("pilz_industrial_motion_planner.request_adapters", "configured_adapters"),
      rclcpp::Parameter("preview_only", false)});
  rclcpp::Node node("pipeline_import_test", configured);
  ASSERT_FALSE(node.has_parameter("pilz_industrial_motion_planner.planning_plugin"));
  EXPECT_EQ(hb_robot_skills::declarePlanningPipeline(node, "pilz_industrial_motion_planner"),
            "pilz_industrial_motion_planner/CommandPlanner");
  EXPECT_EQ(node.get_parameter("pilz_industrial_motion_planner.request_adapters").as_string(), "configured_adapters");
  EXPECT_FALSE(node.has_parameter("preview_only"));
  ASSERT_TRUE(node.set_parameter(rclcpp::Parameter("pilz_industrial_motion_planner.request_adapters", "selected_adapters")).successful);
  hb_robot_skills::declarePlanningPipeline(node, "pilz_industrial_motion_planner");
  EXPECT_EQ(node.get_parameter("pilz_industrial_motion_planner.request_adapters").as_string(), "selected_adapters");
}

TEST_F(InspectCutRuntime, MissingPipelineFailsWithoutChoosingChomp) {
  rclcpp::Node node("pipeline_missing_test", options());
  EXPECT_THROW(hb_robot_skills::declarePlanningPipeline(node, ""), std::invalid_argument);
  EXPECT_THROW(hb_robot_skills::declarePlanningPipeline(node, "pilz_industrial_motion_planner"), std::runtime_error);
}

TEST_F(InspectCutRuntime, HeartbeatsContinueWithParentExecutorBlocked) {
  auto owner = std::make_shared<rclcpp::Node>("isolated_receiver_test", options());
  hb_robot_skills::IsolatedCallbackNode receiver(*owner, "_supervision");
  hb_robot_skills::StationaryPlatformMonitor monitor(receiver.node());
  EXPECT_NE(receiver.node().get_node_base_interface()->get_context(), context);
  EXPECT_EQ(receiver.node().get_node_base_interface()->get_context()->get_domain_id(), context->get_domain_id());
  std::atomic<unsigned> received{0};
  auto sub = receiver.node().create_subscription<std_msgs::msg::UInt64>(
      "/isolated_receiver_test/heartbeat", rclcpp::QoS(1).best_effort(),
      [&](std_msgs::msg::UInt64::ConstSharedPtr) { ++received; });
  receiver.start();
  auto pub = owner->create_publisher<std_msgs::msg::UInt64>("/isolated_receiver_test/heartbeat", rclcpp::QoS(1).best_effort());
  auto platform_pub=owner->create_publisher<History::Message>("/platform_supervision",rclcpp::QoS(10).reliable());
  const auto discovered = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || platform_pub->get_subscription_count()==0) && std::chrono::steady_clock::now() < discovered)
    std::this_thread::sleep_for(10ms);
  ASSERT_GT(pub->get_subscription_count(), 0u);
  ASSERT_GT(platform_pub->get_subscription_count(),0u);

  std::mutex mutex;
  std::condition_variable cv;
  bool blocked = false, release = false;
  auto timer = owner->create_wall_timer(10ms, [&] {
    std::unique_lock<std::mutex> lock(mutex);
    blocked = true; cv.notify_all();
    cv.wait(lock, [&] { return release; });
  });
  rclcpp::ExecutorOptions executor_options; executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(owner);
  std::thread spin([&] { executor.spin(); });
  bool entered;
  {
    std::unique_lock<std::mutex> lock(mutex);
    entered = cv.wait_for(lock, 3s, [&] { return blocked; });
  }
  const auto before = received.load();
  const auto platform_before=monitor.snapshot().callbacks;
  const auto deadline = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < deadline) {
    std_msgs::msg::UInt64 message; message.data = 1;
    pub->publish(message);
    platform_pub->publish(stablePlatform());
    std::this_thread::sleep_for(10ms);
  }
  const auto after = received.load();
  const auto platform_after=monitor.snapshot();
  executor.cancel();
  { std::lock_guard<std::mutex> lock(mutex); release = true; }
  cv.notify_all(); spin.join(); receiver.stop();
  EXPECT_TRUE(entered);
  EXPECT_GT(after, before + 2);
  EXPECT_GT(platform_after.callbacks,platform_before+2);
  EXPECT_TRUE(platform_after.stable);
  EXPECT_TRUE(context->is_valid());
}

TEST_F(InspectCutRuntime, PlatformInterlockWorksWithoutTaskStateOrTorchPublishers) {
  auto owner = std::make_shared<rclcpp::Node>("platform_inspection_test", options());
  hb_robot_skills::IsolatedCallbackNode receiver(*owner, "_supervision");
  hb_robot_skills::PlatformSupervisionClient client(receiver.node(), 750ms);
  using Platform = hb_robot_skills::PlatformSupervisionClient::Message;
  auto publisher = owner->create_publisher<Platform>("/platform_supervision", rclcpp::QoS(10).reliable());
  receiver.start();
  auto wait = [](const auto& predicate) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!predicate() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(5ms);
    return predicate();
  };
  ASSERT_TRUE(wait([&] { return publisher->get_subscription_count() > 0; }));
  EXPECT_FALSE(client.stable());
  EXPECT_NE(client.failureReason().find("predicate=platform_received"),std::string::npos);
  Platform message;
  message.state = Platform::STABLE;
  message.supervision_valid = true;
  message.imu_stable = true;
  message.reason = "stable fixture";
  publisher->publish(message);
  ASSERT_TRUE(wait([&] { return client.snapshot().reason == message.reason; }));
  EXPECT_TRUE(client.stable());
  EXPECT_TRUE(client.waitForStable(100ms));
  EXPECT_TRUE(client.failureReason().empty());

  // Each production platform condition independently prevents inspection motion.
  for (unsigned failure = 0; failure != 5; ++failure) {
    auto invalid = message;
    invalid.reason = "invalid fixture " + std::to_string(failure);
    if (failure == 0) invalid.hard_motion_detected = true;
    if (failure == 1) invalid.imu_stable = false;
    if (failure == 2) invalid.supervision_valid = false;
    if (failure == 3) invalid.state = Platform::UNCERTAIN;
    if (failure == 4) invalid.state = Platform::UNTRUSTED;
    publisher->publish(invalid);
    ASSERT_TRUE(wait([&] { return client.snapshot().reason == invalid.reason; }));
    EXPECT_FALSE(client.stable());
    const char* predicates[]={"platform_no_hard_motion","platform_imu_stable","platform_supervision_valid",
                              "platform_state_stable","platform_state_stable"};
    EXPECT_NE(client.failureReason().find(std::string("predicate=")+predicates[failure]),std::string::npos);
    // Cancellation remains available even with no forthcoming stable sample.
    EXPECT_FALSE(client.waitForStable(5s, [] { return true; }));
  }
  message.reason = "restored fixture";
  publisher->publish(message);
  ASSERT_TRUE(wait([&] { return client.snapshot().reason == message.reason; }));
  EXPECT_TRUE(client.stable());
  ASSERT_TRUE(wait([&] { return !client.fresh(); }));
  EXPECT_FALSE(client.stable());
  EXPECT_EQ(client.reason(), "Platform supervision heartbeat missing or stale");
  EXPECT_NE(client.failureReason().find("predicate=platform_fresh"),std::string::npos);
  EXPECT_NE(client.failureReason().find("platform_limit_ms=750"),std::string::npos);
}
