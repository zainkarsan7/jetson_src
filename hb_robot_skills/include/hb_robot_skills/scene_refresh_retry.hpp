#pragma once

#include <chrono>
#include <functional>
#include <stdexcept>

namespace hb_robot_skills {

struct SceneRefreshPolicy {
  int attempts = 3;  // Total attempts, including the first request.
  std::chrono::milliseconds retry_delay{250};

  void validate() const {
    if (attempts < 1 || attempts > 10 || retry_delay.count() < 0 ||
        retry_delay > std::chrono::seconds(2))
      throw std::invalid_argument("Invalid scene refresh retry policy");
  }
};

struct SceneRefreshResult { bool confirmed = false; int attempts = 0; };

// Retry only a failed read. Guard exceptions (cancellation, changed identity or
// invalidated measurement) propagate; they must never become transport retries.
// The existing MoveIt request supplies its own reply deadline. No additional
// ROS participant, scene mutation, acquisition or motion is created here.
inline SceneRefreshResult retrySceneRefresh(
    const SceneRefreshPolicy& policy, const std::function<bool()>& request,
    const std::function<void()>& guard,
    const std::function<void(std::chrono::milliseconds)>& wait,
    const std::function<void(const char*, int)>& report) {
  policy.validate();
  for (int attempt = 1; attempt <= policy.attempts; ++attempt) {
    guard();
    report("request", attempt);
    const bool confirmed = request();
    // A late successful reply must not override cancellation or motion observed
    // while the synchronous request was waiting.
    guard();
    if (confirmed) {
      report("confirmed", attempt);
      return {true, attempt};
    }
    report(attempt == policy.attempts ? "exhausted" : "retry", attempt);
    if (attempt < policy.attempts) {
      guard();
      wait(policy.retry_delay);  // Production wait also checks guard every 20 ms.
      guard();
    }
  }
  return {false, policy.attempts};
}
}  // namespace hb_robot_skills
