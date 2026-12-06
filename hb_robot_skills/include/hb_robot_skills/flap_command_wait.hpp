#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <algorithm>
#include <chrono>
#include <functional>
#include <future>
#include <string>
#include <stdexcept>
#include <thread>

namespace hb_robot_skills {

enum class FlapCommandStatus { ACKNOWLEDGED, CANCELED, REJECTED, ERROR };
struct FlapCommandResult {
    FlapCommandStatus status{FlapCommandStatus::ERROR};
    std::string stage{"service_discovery"};
    std::string message;
    int64_t request_id{-1};
    double elapsed_ms{0};
    double acknowledgement_ms{-1};
};

// For a stationary, torch-OFF phase only. A delayed ROS reply is not a flap
// failure: keep ONE request pending until its reply or explicit cancellation.
// The response acknowledges the commanded angle, not a physical limit switch.
// The caller must revalidate normal motion/ignition admission after this wait.
inline FlapCommandResult waitForFlapCommand(
    const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr& client,
    bool closed, std::chrono::milliseconds travel_time,
    const std::function<bool()>& canceled,
    const std::function<void(const FlapCommandResult&)>& progress = {})
{
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    FlapCommandResult result;
    const auto started = Clock::now();
    auto next_report = started;
    const auto elapsed = [&] {
        result.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now()-started).count();
    };
    const auto interrupted = [&] {
        if (!canceled()) return false;
        result.status = FlapCommandStatus::CANCELED;
        result.message = "Canceled while waiting for flap";
        elapsed();
        return true;
    };
    const auto report = [&] {
        elapsed();
        if (Clock::now() >= next_report) {
            if (progress) progress(result);
            next_report = Clock::now() + 2s;
        }
    };
    try {
        if (!client) throw std::invalid_argument("Flap client unavailable");
        for (;;) {
            if (interrupted()) return result;
            if (client->service_is_ready()) break;
            report();
            std::this_thread::sleep_for(20ms);
        }
        if (interrupted()) return result;
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = closed;
        auto pending = client->async_send_request(request);
        result.request_id = pending.request_id;
        // Removal is harmless after a consumed reply, and necessary on cancel
        // or exceptions so an absent server cannot leak pending promises.
        struct RemovePending {
            rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client;
            int64_t id;
            ~RemovePending() { client->remove_pending_request(id); }
        } cleanup{client, pending.request_id};
        result.stage = "service_reply";
        next_report = Clock::now();
        for (;;) {
            // Cancellation wins even if a late successful reply is ready.
            if (interrupted()) return result;
            if (pending.wait_for(0ms) == std::future_status::ready) break;
            report();
            std::this_thread::sleep_for(20ms);
        }
        const auto response = pending.get();
        elapsed();
        result.acknowledgement_ms = result.elapsed_ms;
        result.message = response->message;
        if (!response->success) {
            result.status = FlapCommandStatus::REJECTED;
            return result;
        }
        result.stage = "travel_dwell";
        if (progress) progress(result);
        const auto travel_until = Clock::now() + travel_time;
        while (Clock::now() < travel_until) {
            if (interrupted()) return result;
            std::this_thread::sleep_for(std::min(Clock::duration(20ms), travel_until-Clock::now()));
        }
        if (interrupted()) return result;
        elapsed();
        result.stage = "complete";
        result.status = FlapCommandStatus::ACKNOWLEDGED;
    } catch (const std::exception& error) {
        result.status = FlapCommandStatus::ERROR;
        result.message = error.what();
        elapsed();
    }
    return result;
}
}  // namespace hb_robot_skills
