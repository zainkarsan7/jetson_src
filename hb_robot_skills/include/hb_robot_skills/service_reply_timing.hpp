#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace hb_robot_skills {
// Diagnostic timestamps only. Shared ownership lets a response callback outlive
// its waiting worker without capturing the node/controller. No timeout policy.
struct ServiceReplyTiming {
    using Clock = std::chrono::steady_clock;
    inline static std::atomic<uint64_t> next_operation{0};
    const uint64_t operation = ++next_operation;
    const Clock::time_point sent = Clock::now();
    std::atomic<int64_t> request_id{-1};
    std::atomic<int64_t> callback_ns{-1};

    void received() {
        callback_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now() - sent).count());
    }
    double elapsedMs() const {
        return std::chrono::duration<double, std::milli>(Clock::now() - sent).count();
    }
    double callbackMs() const {
        const auto ns = callback_ns.load();
        return ns < 0 ? -1.0 : static_cast<double>(ns) / 1e6;
    }
    // rclcpp fulfills the promise before calling the response callback. A waiter
    // can therefore run first; -1 means not sampled yet, never a failure verdict.
};
}  // namespace hb_robot_skills
