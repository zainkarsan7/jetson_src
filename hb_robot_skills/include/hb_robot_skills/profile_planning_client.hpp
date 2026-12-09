#pragma once

#include "hb_robot_interfaces/isolated_callback_node.hpp"
#include <moveit_msgs/action/move_group.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <action_msgs/msg/goal_status.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <iomanip>
#include <random>
#include <sstream>

namespace hb_robot_skills {

// Planning only. A stable goal ID lets us recover a completed result even when
// the goal-acceptance reply was lost. Never use this retry protocol for execution.
class ProfilePlanningClient {
public:
  using Action = moveit_msgs::action::MoveGroup;
  using Send = Action::Impl::SendGoalService;
  using Get = Action::Impl::GetResultService;
  using CancelService = action_msgs::srv::CancelGoal;
  using Clock = std::chrono::steady_clock;
  using Cancel = std::function<bool()>;
  struct Policy {
    int attempts = 3;
    int result_queries = 3;
    std::chrono::milliseconds reply_timeout{3000};
  };
  struct Result {
    Get::Response::SharedPtr response;
    int attempts = 0;
    bool canceled = false;
    std::string reason;
  };

  explicit ProfilePlanningClient(rclcpp::Node& owner)
    : receiver_(owner, "_profile_plan_replies"), logger_(owner.get_logger()),
      context_(owner.get_node_base_interface()->get_context()) {
    const auto base = owner.get_node_topics_interface()->resolve_topic_name("/move_action");
    send_ = receiver_.node().create_client<Send>(base + "/_action/send_goal");
    get_ = receiver_.node().create_client<Get>(base + "/_action/get_result");
    cancel_ = receiver_.node().create_client<CancelService>(base + "/_action/cancel_goal");
    receiver_.start();
  }
  ~ProfilePlanningClient() { receiver_.stop(); }

  Result plan(const moveit_msgs::msg::MotionPlanRequest& motion,
              const Policy& policy, const Cancel& canceled) {
    if (policy.attempts < 1 || policy.result_queries < 1 || policy.reply_timeout.count() <= 0 ||
        !std::isfinite(motion.allowed_planning_time) || motion.allowed_planning_time < 0)
      throw std::invalid_argument("Invalid profile planning reply budget");
    Result result;
    for (int attempt = 1; attempt <= policy.attempts && !stopped(canceled); ++attempt) {
      result.attempts = attempt;
      auto request = std::make_shared<Send::Request>();
      request->goal_id = newId();
      request->goal.request = motion;
      request->goal.planning_options.plan_only = true;
      request->goal.planning_options.look_around = false;
      request->goal.planning_options.replan = false;
      request->goal.planning_options.planning_scene_diff.is_diff = true;
      request->goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
      const auto id = idString(request->goal_id);
      RCLCPP_INFO(logger_, "[PROFILE PLAN] stage=send attempt=%d/%d goal=%s pipeline=%s planner=%s plan_only=1 retained_view=1",
          attempt, policy.attempts, id.c_str(), motion.pipeline_id.c_str(), motion.planner_id.c_str());
      auto acceptance = rpc<Send>(send_, request, policy.reply_timeout, canceled, result.reason);
      if (!stopped(canceled) && acceptance && !acceptance->accepted) {
        result.reason = "goal_rejected";
        RCLCPP_WARN(logger_, "[PROFILE PLAN] stage=rejected goal=%s; planner fallback may run", id.c_str());
        return result;
      }
      if (!acceptance && !stopped(canceled))
        RCLCPP_WARN(logger_, "[PROFILE PLAN] stage=recover_acceptance goal=%s predicate=%s; querying same goal before replanning",
            id.c_str(), result.reason.c_str());

      for (int query = 1; query <= policy.result_queries && !stopped(canceled); ++query) {
        auto read = std::make_shared<Get::Request>();
        read->goal_id = request->goal_id;
        // Allow computation on the first query; later queries only recover the
        // reply. The planner's own allowed_planning_time is unchanged.
        auto timeout = policy.reply_timeout;
        if (query == 1)
          timeout += std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::duration<double>(motion.allowed_planning_time));
        auto response = rpc<Get>(get_, read, timeout, canceled, result.reason);
        if (response && response->status != action_msgs::msg::GoalStatus::STATUS_UNKNOWN) {
          result.response = response;
          result.reason = acceptance ? "result_received" : "result_recovered_after_lost_acceptance";
          RCLCPP_INFO(logger_, "[PROFILE PLAN] stage=result goal=%s attempt=%d query=%d status=%d code=%d points=%zu source=%s",
              id.c_str(), attempt, query, response->status, response->result.error_code.val,
              response->result.planned_trajectory.joint_trajectory.points.size(), result.reason.c_str());
          return result;
        }
        if (response) result.reason = "goal_unknown";
        RCLCPP_WARN(logger_, "[PROFILE PLAN] stage=result_retry goal=%s query=%d/%d predicate=%s motion_started=0",
            id.c_str(), query, policy.result_queries, result.reason.c_str());
        const auto pause_end = Clock::now() + std::chrono::milliseconds(100);
        while (!stopped(canceled) && Clock::now() < pause_end)
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      // Discard this ID before any new plan attempt. A late reply can never be
      // consumed by the next request. Cancel is best effort: this is plan_only.
      cancelPlan(request->goal_id);
      if (stopped(canceled)) break;
      RCLCPP_WARN(logger_, "[PROFILE PLAN] stage=%s attempt=%d/%d predicate=%s retained_fit=1 retained_view=1 motion_started=0",
          attempt < policy.attempts ? "replan_retry" : "retry_exhausted",
          attempt, policy.attempts, result.reason.c_str());
    }
    result.canceled = stopped(canceled);
    if (result.canceled) result.reason = "canceled";
    return result;
  }

private:
  bool stopped(const Cancel& canceled) const {
    return !rclcpp::ok(context_) || (canceled && canceled());
  }
  static unique_identifier_msgs::msg::UUID newId() {
    unique_identifier_msgs::msg::UUID id;
    std::random_device random;
    for (auto& byte : id.uuid) byte = static_cast<uint8_t>(random());
    return id;
  }
  static std::string idString(const unique_identifier_msgs::msg::UUID& id) {
    std::ostringstream text;
    for (auto byte : id.uuid) text << std::hex << std::setw(2) << std::setfill('0') << int(byte);
    return text.str();
  }
  void cancelPlan(const unique_identifier_msgs::msg::UUID& id) {
    try {
      if (!cancel_->service_is_ready()) return;
      auto request = std::make_shared<CancelService::Request>(); request->goal_info.goal_id = id;
      auto future = cancel_->async_send_request(request);
      cancel_->remove_pending_request(future.request_id);
    } catch (const std::exception& e) {
      RCLCPP_WARN(logger_, "[PROFILE PLAN] stage=cancel_send predicate=%s plan_only=1", e.what());
    }
  }
  template<class Service>
  typename Service::Response::SharedPtr rpc(
      const typename rclcpp::Client<Service>::SharedPtr& client,
      const typename Service::Request::SharedPtr& request,
      std::chrono::milliseconds timeout, const Cancel& canceled, std::string& reason) {
    using namespace std::chrono_literals;
    const auto start = Clock::now(), deadline = start + timeout;
    while (!stopped(canceled) && Clock::now() < deadline && !client->service_is_ready())
      client->wait_for_service(20ms);
    if (stopped(canceled)) { reason = "canceled"; return {}; }
    if (!client->service_is_ready()) { reason = "service_unavailable"; return {}; }
    try {
      auto future = client->async_send_request(request);
      struct Cleanup {
        typename rclcpp::Client<Service>::SharedPtr client; int64_t id;
        ~Cleanup() { client->remove_pending_request(id); }
      } cleanup{client, future.request_id};
      while (!stopped(canceled) && Clock::now() < deadline) {
        if (future.wait_for(20ms) == std::future_status::ready) {
          reason = "reply";
          return future.get();
        }
      }
      reason = stopped(canceled) ? "canceled" : "reply_timeout";
    } catch (const std::exception& e) { reason = std::string("rpc_exception:") + e.what(); }
    return {};
  }
  hb_robot::IsolatedCallbackNode receiver_;
  rclcpp::Logger logger_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Client<Send>::SharedPtr send_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Client<CancelService>::SharedPtr cancel_;
};
} // namespace hb_robot_skills
