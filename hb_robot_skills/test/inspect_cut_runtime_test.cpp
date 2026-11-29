#include <gtest/gtest.h>
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"
#include "hb_robot_skills/platform_supervision_client.hpp"
#include <std_msgs/msg/u_int64.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

using namespace std::chrono_literals;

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
  EXPECT_NE(receiver.node().get_node_base_interface()->get_context(), context);
  EXPECT_EQ(receiver.node().get_node_base_interface()->get_context()->get_domain_id(), context->get_domain_id());
  std::atomic<unsigned> received{0};
  auto sub = receiver.node().create_subscription<std_msgs::msg::UInt64>(
      "/isolated_receiver_test/heartbeat", rclcpp::QoS(1).best_effort(),
      [&](std_msgs::msg::UInt64::ConstSharedPtr) { ++received; });
  receiver.start();
  auto pub = owner->create_publisher<std_msgs::msg::UInt64>("/isolated_receiver_test/heartbeat", rclcpp::QoS(1).best_effort());
  const auto discovered = std::chrono::steady_clock::now() + 5s;
  while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < discovered)
    std::this_thread::sleep_for(10ms);
  ASSERT_GT(pub->get_subscription_count(), 0u);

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
  const auto deadline = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < deadline) {
    std_msgs::msg::UInt64 message; message.data = 1;
    pub->publish(message);
    std::this_thread::sleep_for(10ms);
  }
  const auto after = received.load();
  executor.cancel();
  { std::lock_guard<std::mutex> lock(mutex); release = true; }
  cv.notify_all(); spin.join(); receiver.stop();
  EXPECT_TRUE(entered);
  EXPECT_GT(after, before + 2);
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
  Platform message;
  message.state = Platform::STABLE;
  message.supervision_valid = true;
  message.imu_stable = true;
  message.reason = "stable fixture";
  publisher->publish(message);
  ASSERT_TRUE(wait([&] { return client.snapshot().reason == message.reason; }));
  EXPECT_TRUE(client.stable());
  EXPECT_TRUE(client.waitForStable(100ms));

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
}
