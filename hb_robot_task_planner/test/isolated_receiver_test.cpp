#include <gtest/gtest.h>
#include <hb_robot_interfaces/isolated_callback_node.hpp>
#include <hb_robot_interfaces/msg/task_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <atomic>
#include <chrono>
#include <future>
#include <thread>

using namespace std::chrono_literals;

namespace {
template<class Predicate>
bool waitFor(Predicate predicate, std::chrono::milliseconds timeout = 5s) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!predicate() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(5ms);
  return predicate();
}

TEST(IsolatedReceiver, CriticalStreamsContinueWhileOwnerCallbackGroupIsBlocked) {
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init;
  init.set_domain_id(171); // No production topics or robot actions in this test.
  context->init(0, nullptr, init);
  rclcpp::NodeOptions options;
  options.context(context).use_global_arguments(false).enable_rosout(false);
  auto owner = std::make_shared<rclcpp::Node>("receiver_isolation_test", options);
  hb_robot::IsolatedCallbackNode height(*owner, "_height");
  hb_robot::IsolatedCallbackNode task(*owner, "_task");
  EXPECT_NE(height.node().get_node_base_interface()->get_context(), context);
  EXPECT_NE(task.node().get_node_base_interface()->get_context(), context);
  EXPECT_NE(height.node().get_node_base_interface()->get_context(),
            task.node().get_node_base_interface()->get_context());
  EXPECT_EQ(task.node().get_node_base_interface()->get_context()->get_domain_id(), 171u);
  EXPECT_EQ(height.node().get_node_base_interface()->get_context()->get_domain_id(), 171u);

  const auto height_qos = rclcpp::QoS(1);
  const auto task_qos = rclcpp::QoS(1).transient_local();
  auto height_pub = owner->create_publisher<std_msgs::msg::String>("/isolation_test/height", height_qos);
  auto task_pub = owner->create_publisher<hb_robot_interfaces::msg::TaskState>("/isolation_test/task", task_qos);
  // A late isolated subscriber must still receive the retained TaskState.
  hb_robot_interfaces::msg::TaskState retained;
  retained.geometry_version = 42;
  task_pub->publish(retained);
  std::atomic<unsigned> height_received{0}, task_received{0};
  std::atomic<uint64_t> geometry{0};
  auto height_sub = height.node().create_subscription<std_msgs::msg::String>(
      "/isolation_test/height", height_qos,
      [&](std_msgs::msg::String::ConstSharedPtr) { ++height_received; });
  auto task_sub = task.node().create_subscription<hb_robot_interfaces::msg::TaskState>(
      "/isolation_test/task", task_qos,
      [&](hb_robot_interfaces::msg::TaskState::ConstSharedPtr state) {
        geometry.store(state->geometry_version); ++task_received;
      });
  EXPECT_EQ(height_sub->get_actual_qos().get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(height_sub->get_actual_qos().get_rmw_qos_profile().durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
  EXPECT_EQ(height_sub->get_actual_qos().get_rmw_qos_profile().depth, 1u);
  EXPECT_EQ(task_sub->get_actual_qos().get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(task_sub->get_actual_qos().get_rmw_qos_profile().durability, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  EXPECT_EQ(task_sub->get_actual_qos().get_rmw_qos_profile().depth, 1u);
  height.start(); task.start();
  EXPECT_TRUE(waitFor([&] { return geometry.load() == 42; }));
  EXPECT_TRUE(waitFor([&] { return height_pub->get_subscription_count() > 0; }));

  std::promise<void> release;
  const auto released = release.get_future().share();
  std::atomic<bool> entered{false}, left{false};
  // Action callbacks in the BT use this owner's default mutually exclusive
  // group. Deliberately hold it, even though the owner has two executor threads.
  auto blocker = owner->create_wall_timer(5ms, [&] {
    entered.store(true);
    released.wait_for(3s);
    left.store(true);
  });
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::MultiThreadedExecutor executor(executor_options, 2);
  executor.add_node(owner);
  std::thread spin([&] { executor.spin(); });
  EXPECT_TRUE(waitFor([&] { return entered.load(); }, 1s));
  const auto height_before = height_received.load(), task_before = task_received.load();
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < deadline) {
    std_msgs::msg::String status; status.data = "HOME,0,1,0,1,1,0,0,1,0,1,0";
    height_pub->publish(status);
    task_pub->publish(retained);
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_FALSE(left.load());
  EXPECT_GT(height_received.load(), height_before + 5);
  EXPECT_GT(task_received.load(), task_before + 5);
  blocker->cancel();
  release.set_value();
  executor.cancel(); spin.join();
  height.stop(); task.stop();
  const auto stopped_count = height_received.load();
  height_pub->publish(std_msgs::msg::String{});
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(height_received.load(), stopped_count);
  EXPECT_TRUE(context->is_valid()); // Stopping a receiver must not stop its owner.
  context->shutdown("test complete");
}

TEST(IsolatedReceiver, ImmediateStopAndRepeatedStopLeaveOwnerAlive) {
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init; init.set_domain_id(171);
  context->init(0, nullptr, init);
  rclcpp::NodeOptions options;
  options.context(context).use_global_arguments(false).enable_rosout(false);
  rclcpp::Node owner("receiver_lifecycle_test", options);
  for (unsigned i = 0; i < 8; ++i) {
    hb_robot::IsolatedCallbackNode receiver(owner, "_receiver");
    receiver.start();
    receiver.stop();
    receiver.stop();
    EXPECT_TRUE(context->is_valid());
  }
  context->shutdown("test complete");
}
} // namespace
