#pragma once

#include <hb_robot_interfaces/msg/platform_supervision.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

namespace hb_robot_skills {

// Used only after robot stop confirmation. Motion interlocks are unchanged.
struct StationaryMeasurementRetry : std::runtime_error {
  using std::runtime_error::runtime_error;
};
struct StationaryMeasurementInvalidated : std::runtime_error {
  using std::runtime_error::runtime_error;
};

class StationaryPlatformHistory {
public:
  using Message = hb_robot_interfaces::msg::PlatformSupervision;
  using Clock = std::chrono::steady_clock;
  struct Token { uint64_t continuity = 0, motion = 0; };
  struct Snapshot {
    Message message;
    Token token;
    bool received = false, fresh = false, stable = false;
    double age_ms = -1, gap_ms = 0, max_gap_ms = 0;
    uint64_t callbacks = 0;
    std::string motion_reason;
    std::string detail() const {
      std::ostringstream out;
      out << "platform_age_ms=" << age_ms << " platform_limit_ms=750"
          << " fresh=" << fresh << " state=" << int(message.state)
          << " supervision=" << message.supervision_valid << " imu=" << message.imu_stable
          << " hard_motion=" << message.hard_motion_detected
          << " callbacks=" << callbacks << " callback_gap_ms=" << gap_ms
          << " max_callback_gap_ms=" << max_gap_ms << " continuity_epoch=" << token.continuity
          << " motion_epoch=" << token.motion << " reason='" << message.reason << "'";
      return out.str();
    }
  };
  static constexpr std::chrono::milliseconds timeout{750};
  static bool reportedMotion(const Message& message) {
    // UNTRUSTED/imu_stable=false alone may mean missing IMU samples, not motion.
    return message.hard_motion_detected ||
        (message.mpu6050.valid && !message.mpu6050.stable) ||
        (message.mpu6050_2.valid && !message.mpu6050_2.stable);
  }
  static bool authorized(const Message& message) {
    return message.state == Message::STABLE && message.supervision_valid &&
        message.imu_stable && !reportedMotion(message);
  }
  void observe(const Message& message, Clock::time_point now) {
    if (state_.received) {
      state_.gap_ms = std::chrono::duration<double, std::milli>(now-received_).count();
      state_.max_gap_ms = std::max(state_.max_gap_ms, state_.gap_ms);
      if (now-received_ > timeout) ++state_.token.continuity;
    }
    // Preserve events even when stable feedback returns before the worker checks.
    if (!authorized(message)) ++state_.token.continuity;
    if (reportedMotion(message)) {
      ++state_.token.motion;
      state_.motion_reason = message.reason;
    }
    state_.message = message;
    state_.received = true;
    ++state_.callbacks;
    received_ = now;
  }
  Snapshot snapshot(Clock::time_point now) const {
    auto result = state_;
    if (result.received)
      result.age_ms = std::chrono::duration<double, std::milli>(now-received_).count();
    result.fresh = result.received && now >= received_ && now-received_ <= timeout;
    result.stable = result.fresh && authorized(result.message);
    return result;
  }
  static void check(const Token& token, const Snapshot& state, const char* stage) {
    const std::string prefix = std::string("stage=") + stage + " ";
    if (state.token.motion != token.motion || reportedMotion(state.message))
      throw StationaryMeasurementInvalidated(prefix + "predicate=platform_no_motion_since_station measurement_invalidated=1 " +
          state.detail() + " movement_reason='" + state.motion_reason + "'");
    if (!state.stable || state.token.continuity != token.continuity)
      throw StationaryMeasurementRetry(prefix + "predicate=platform_measurement_continuity " + state.detail());
  }
private:
  Snapshot state_;
  Clock::time_point received_{};
};

// Owned by a dedicated IsolatedCallbackNode, never by the cloud-processing node.
class StationaryPlatformMonitor {
public:
  using History = StationaryPlatformHistory;
  explicit StationaryPlatformMonitor(rclcpp::Node& node) {
    subscription_ = node.create_subscription<History::Message>(
        "/platform_supervision", rclcpp::QoS(10).reliable(),
        [this](History::Message::ConstSharedPtr message) {
          { std::lock_guard<std::mutex> lock(mutex_);
            history_.observe(*message, History::Clock::now()); }
          changed_.notify_all();
        });
  }
  History::Snapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return history_.snapshot(History::Clock::now());
  }
  void waitForUpdate() {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock, std::chrono::milliseconds(50));
  }
private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  History history_;
  rclcpp::Subscription<History::Message>::SharedPtr subscription_;
};
}  // namespace hb_robot_skills
