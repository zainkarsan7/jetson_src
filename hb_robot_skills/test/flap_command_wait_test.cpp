#include "hb_robot_skills/flap_command_wait.hpp"
#include <gtest/gtest.h>
#include <atomic>

using namespace std::chrono_literals;
using hb_robot_skills::FlapCommandStatus;
using hb_robot_skills::waitForFlapCommand;

class FlapCommandWait : public ::testing::Test {
protected:
    using Service = std_srvs::srv::SetBool;
    std::shared_ptr<rclcpp::Context> context;
    rclcpp::Node::SharedPtr node, bridge;
    rclcpp::CallbackGroup::SharedPtr replies;
    rclcpp::Client<Service>::SharedPtr client;
    rclcpp::Service<Service>::SharedPtr service;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
    std::thread spin;
    std::atomic<int> requests{0};
    std::atomic<bool> last_closed{false}, stop{false}, release_default{false};

    void SetUp() override {
        context = std::make_shared<rclcpp::Context>();
        context->init(0, nullptr);
        rclcpp::NodeOptions options;
        options.context(context);
        node = std::make_shared<rclcpp::Node>("flap_wait_test", options);
        bridge = std::make_shared<rclcpp::Node>("flap_test_bridge", options);
        replies = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client = node->create_client<Service>("/test_flap/set_closed", rmw_qos_profile_services_default, replies);
        rclcpp::ExecutorOptions exec_options;
        exec_options.context = context;
        executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(exec_options, 2);
        executor->add_node(node);
        executor->add_node(bridge);
        spin = std::thread([this] { executor->spin(); });
    }
    void TearDown() override {
        release_default = true;
        executor->cancel();
        // AlreadyCanceled can finish before the spin thread starts. Closing
        // its context prevents a later spin() from losing the cancellation.
        context->shutdown("test complete");
        spin.join();
    }
    void serve(std::chrono::milliseconds delay = 0ms, bool success = true) {
        service = bridge->create_service<Service>("/test_flap/set_closed",
            [this, delay, success](const Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
                ++requests;
                last_closed = request->data;
                std::this_thread::sleep_for(delay);
                response->success = success;
                response->message = success ? "Servo angle acknowledged" : "Servo rejected command";
            });
        ASSERT_TRUE(client->wait_for_service(2s));
    }
    auto canceled() { return [this] { return stop.load() || !context->is_valid(); }; }
};

TEST_F(FlapCommandWait, DelayedReplyBeyondFormerTwoSecondDeadlineStillSucceeds) {
    serve(2300ms);
    std::atomic<bool> default_entered{false};
    auto timer = node->create_wall_timer(1ms, [&] {
        default_entered = true;
        while (!release_default) std::this_thread::sleep_for(5ms);
    });
    const auto deadline = std::chrono::steady_clock::now()+2s;
    while (!default_entered && std::chrono::steady_clock::now()<deadline) std::this_thread::sleep_for(5ms);
    EXPECT_TRUE(default_entered);
    int reply_reports = 0;
    const auto result = waitForFlapCommand(client, true, 40ms, canceled(), [&](const auto& progress) {
        if (progress.stage == "service_reply") ++reply_reports;
    });
    release_default = true;
    timer->cancel();
    EXPECT_EQ(result.status, FlapCommandStatus::ACKNOWLEDGED);
    EXPECT_GE(result.acknowledgement_ms, 2300.0);
    EXPECT_GE(result.elapsed_ms-result.acknowledgement_ms, 39.0);
    EXPECT_GE(reply_reports, 2);
    EXPECT_EQ(requests, 1); // Never duplicate the command while waiting.
    EXPECT_TRUE(last_closed);
    EXPECT_FALSE(client->remove_pending_request(result.request_id));
}

TEST_F(FlapCommandWait, CancellationRemovesOutstandingRequestAndDoesNotAcceptLateReply) {
    serve(300ms);
    std::thread cancel([&] {
        while (requests.load()==0) std::this_thread::sleep_for(2ms);
        stop = true;
    });
    const auto result = waitForFlapCommand(client, true, 0ms, canceled());
    cancel.join();
    EXPECT_EQ(result.status, FlapCommandStatus::CANCELED);
    EXPECT_EQ(result.stage, "service_reply");
    EXPECT_LT(result.elapsed_ms, 250.0);
    EXPECT_EQ(requests, 1);
    EXPECT_FALSE(client->remove_pending_request(result.request_id));
}

TEST_F(FlapCommandWait, ExplicitBridgeRejectionIsNotTreatedAsSuccessOrRetried) {
    serve(0ms, false);
    const auto result = waitForFlapCommand(client, true, 500ms, canceled());
    EXPECT_EQ(result.status, FlapCommandStatus::REJECTED);
    EXPECT_EQ(result.message, "Servo rejected command");
    EXPECT_EQ(requests, 1);
    EXPECT_FALSE(client->remove_pending_request(result.request_id));
}

TEST_F(FlapCommandWait, MissingServiceWaitIsCancelableWithoutSending) {
    const auto started = std::chrono::steady_clock::now();
    const auto result = waitForFlapCommand(client, false, 0ms, [&] {
        return std::chrono::steady_clock::now()-started > 60ms;
    });
    EXPECT_EQ(result.status, FlapCommandStatus::CANCELED);
    EXPECT_EQ(result.stage, "service_discovery");
    EXPECT_EQ(result.request_id, -1);
    EXPECT_EQ(requests, 0);
}

TEST_F(FlapCommandWait, ServiceCanAppearDuringWait) {
    bool announced = false;
    const auto result = waitForFlapCommand(client, false, 0ms, canceled(), [&](const auto& progress) {
        if (progress.stage == "service_discovery" && !announced) {
            announced = true;
            serve();
        }
    });
    EXPECT_TRUE(announced);
    EXPECT_EQ(result.status, FlapCommandStatus::ACKNOWLEDGED);
    EXPECT_EQ(requests, 1);
    EXPECT_FALSE(last_closed);
}

TEST_F(FlapCommandWait, CancellationAfterAcknowledgementInterruptsTravelDwell) {
    serve();
    const auto result = waitForFlapCommand(client, false, 500ms, canceled(), [&](const auto& progress) {
        if (progress.stage == "travel_dwell") stop = true;
    });
    EXPECT_EQ(result.status, FlapCommandStatus::CANCELED);
    EXPECT_EQ(result.stage, "travel_dwell");
    EXPECT_LT(result.elapsed_ms-result.acknowledgement_ms, 50.0);
}

TEST_F(FlapCommandWait, AlreadyCanceledNeverDispatches) {
    serve();
    stop = true;
    const auto result = waitForFlapCommand(client, true, 0ms, canceled());
    EXPECT_EQ(result.status, FlapCommandStatus::CANCELED);
    EXPECT_EQ(requests, 0);
}
