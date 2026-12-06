#include <gtest/gtest.h>
#include <std_srvs/srv/set_bool.hpp>
#include "hb_robot_skills/isolated_service_executor.hpp"
using namespace std::chrono_literals;
TEST(HeightReplies, ProgressWithoutParentExecutorAndLateReplyRemainsLate) {
  if(!rclcpp::ok()){int argc=0;rclcpp::init(argc,nullptr);}
  auto owner=std::make_shared<rclcpp::Node>("height_owner_never_spun");
  auto device=std::make_shared<rclcpp::Node>("height_mock");
  std::atomic<int> delay{10};
  auto service=device->create_service<std_srvs::srv::SetBool>("/height_reply_test",
    [&delay](const std_srvs::srv::SetBool::Request::SharedPtr, std_srvs::srv::SetBool::Response::SharedPtr response){
      std::this_thread::sleep_for(std::chrono::milliseconds(delay.load()));response->success=true;
    });
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(device);
  std::thread thread([&]{executor.spin();});
  struct Join {rclcpp::Executor& e;std::thread& t;~Join(){e.cancel();t.join();}} join{executor,thread};
  hb_robot_skills::IsolatedServiceExecutor replies(*owner,0);
  auto client=replies.node().create_client<std_srvs::srv::SetBool>("/height_reply_test");
  ASSERT_TRUE(client->wait_for_service(3s));
  auto request=std::make_shared<std_srvs::srv::SetBool::Request>();request->data=true;
  auto future=client->async_send_request(request);
  ASSERT_EQ(future.wait_for(500ms),std::future_status::ready);EXPECT_TRUE(future.get()->success);
  delay=250;auto late=client->async_send_request(request);
  EXPECT_EQ(late.wait_for(50ms),std::future_status::timeout);
  EXPECT_EQ(late.wait_for(500ms),std::future_status::ready);
}
