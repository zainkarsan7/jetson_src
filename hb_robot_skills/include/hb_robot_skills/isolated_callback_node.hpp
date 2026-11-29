#pragma once
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <thread>

namespace hb_robot_skills {
// A separate executor alone still shares the parent's middleware participant.
// Keep small supervision subscriptions on their own context, with no image,
// cloud, action-result or parameter-service traffic on this participant.
class IsolatedCallbackNode {
public:
  explicit IsolatedCallbackNode(rclcpp::Node& owner, const std::string& suffix)
      : context_(std::make_shared<rclcpp::Context>()) {
    const auto parent = owner.get_node_base_interface()->get_context();
    auto init = parent->get_init_options();
    init.set_domain_id(parent->get_domain_id());
    context_->init(0, nullptr, init);
    rclcpp::NodeOptions options;
    options.context(context_).use_global_arguments(false).enable_rosout(false)
        .start_parameter_services(false).start_parameter_event_publisher(false);
    node_ = std::make_shared<rclcpp::Node>(
        std::string(owner.get_name()) + suffix, owner.get_namespace(), options);
    rclcpp::ExecutorOptions execution;
    execution.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(execution);
    executor_->add_node(node_);
  }
  rclcpp::Node& node() { return *node_; }
  void start() { thread_ = std::thread([this] { executor_->spin(); }); }
  void stop() {
    executor_->cancel();
    if (thread_.joinable()) thread_.join();
  }
  ~IsolatedCallbackNode() {
    stop();
    executor_->remove_node(node_);
    node_.reset();
    context_->shutdown("isolated supervision receiver stopped");
  }
  IsolatedCallbackNode(const IsolatedCallbackNode&) = delete;
  IsolatedCallbackNode& operator=(const IsolatedCallbackNode&) = delete;
private:
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
};
} // namespace hb_robot_skills
