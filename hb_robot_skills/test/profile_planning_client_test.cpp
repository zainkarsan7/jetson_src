#include <gtest/gtest.h>
#include "hb_robot_skills/profile_planning_client.hpp"
#include "hb_robot_skills/profile_approval.hpp"
#include <atomic>
#include <mutex>

using Client = hb_robot_skills::ProfilePlanningClient;
using namespace std::chrono_literals;
namespace {
class PlanningReplies : public ::testing::Test {
protected:
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr owner;
  std::unique_ptr<hb_robot::IsolatedCallbackNode> server;
  std::unique_ptr<Client> client;
  rclcpp::Service<Client::Send>::SharedPtr send;
  rclcpp::Service<Client::Get>::SharedPtr get;
  rclcpp::Service<Client::CancelService>::SharedPtr cancel;
  std::atomic<int> sends{0}, reads{0}, cancels{0};
  std::function<bool(int)> accept_reply = [](int){return true;};
  std::function<bool(int)> result_reply = [](int){return true;};
  bool reject=false, unknown=false;
  bool late_old_reply=false;
  std::shared_ptr<rmw_request_id_t> old_header;
  std::mutex mutex;
  std::vector<Client::Send::Request> goals;
  std::vector<unique_identifier_msgs::msg::UUID> result_ids;
  void SetUp() override {
    context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
    rclcpp::NodeOptions options;options.context(context).use_global_arguments(false).enable_rosout(false);
    owner=std::make_shared<rclcpp::Node>("profile_planning_test",options);
    server=std::make_unique<hb_robot::IsolatedCallbackNode>(*owner,"_fake_moveit");
    send=server->node().create_service<Client::Send>("/move_action/_action/send_goal",
      [this](std::shared_ptr<rmw_request_id_t> header,std::shared_ptr<Client::Send::Request> request){
        const int n=++sends;
        {std::lock_guard<std::mutex> lock(mutex);goals.push_back(*request);}
        if(accept_reply(n)){Client::Send::Response r;r.accepted=!reject;send->send_response(*header,r);}
      });
    get=server->node().create_service<Client::Get>("/move_action/_action/get_result",
      [this](std::shared_ptr<rmw_request_id_t> header,std::shared_ptr<Client::Get::Request> request){
        const int n=++reads;
        {std::lock_guard<std::mutex> lock(mutex);result_ids.push_back(request->goal_id);}
        if(late_old_reply && n==1) old_header=header;
        if(late_old_reply && n==3 && old_header) {
          Client::Get::Response late;late.status=4;late.result.error_code.val=1;
          trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={999.0};
          late.result.planned_trajectory.joint_trajectory.points={p};get->send_response(*old_header,late);
        }
        if(result_reply(n)) {
          Client::Get::Response r;r.status=unknown?0:4;r.result.error_code.val=1;
          r.result.planned_trajectory.joint_trajectory.joint_names={"test_joint"};
          trajectory_msgs::msg::JointTrajectoryPoint point;point.positions={0.25};
          r.result.planned_trajectory.joint_trajectory.points={point};get->send_response(*header,r);
        }
      });
    cancel=server->node().create_service<Client::CancelService>("/move_action/_action/cancel_goal",
      [this](const std::shared_ptr<Client::CancelService::Request>,std::shared_ptr<Client::CancelService::Response> r){++cancels;r->return_code=0;});
    server->start();client=std::make_unique<Client>(*owner);
    auto probe=owner->create_client<Client::Send>("/move_action/_action/send_goal");
    ASSERT_TRUE(probe->wait_for_service(5s));std::this_thread::sleep_for(300ms);
    // Owner executor is deliberately not spun: replies must be independent.
  }
  void TearDown() override {
    client.reset();server->stop();send.reset();get.reset();cancel.reset();server.reset();
    owner.reset();context->shutdown("test finished");
  }
  moveit_msgs::msg::MotionPlanRequest request() {
    moveit_msgs::msg::MotionPlanRequest r;r.group_name="test";r.pipeline_id="pilz_industrial_motion_planner";
    r.planner_id="PTP";r.allowed_planning_time=.01;return r;
  }
};
}

TEST_F(PlanningReplies, LostAcceptanceRecoversSamePlanWithoutResubmission) {
  accept_reply=[](int){return false;};
  auto result=client->plan(request(),{3,3,250ms},{});
  ASSERT_TRUE(result.response);EXPECT_EQ(result.reason,"result_recovered_after_lost_acceptance");
  EXPECT_EQ(sends,1);EXPECT_EQ(reads,1);
  std::lock_guard<std::mutex> lock(mutex);
  EXPECT_EQ(goals[0].goal_id,result_ids[0]);EXPECT_TRUE(goals[0].goal.planning_options.plan_only);
  EXPECT_FALSE(goals[0].goal.planning_options.replan);
}
TEST_F(PlanningReplies, LostResultReplyQueriesSameGoalAgain) {
  result_reply=[](int n){return n>1;};
  auto result=client->plan(request(),{3,3,250ms},{});
  ASSERT_TRUE(result.response);EXPECT_EQ(sends,1);EXPECT_EQ(reads,2);
  std::lock_guard<std::mutex> lock(mutex);EXPECT_EQ(result_ids[0],result_ids[1]);
}
TEST_F(PlanningReplies, RetryUsesNewIdButRetainsMotionRequest) {
  late_old_reply=true;
  result_reply=[](int n){return n>2;};
  auto result=client->plan(request(),{3,2,250ms},{});
  ASSERT_TRUE(result.response);EXPECT_EQ(result.attempts,2);EXPECT_EQ(sends,2);
  ASSERT_EQ(result.response->result.planned_trajectory.joint_trajectory.points.size(),1u);
  EXPECT_EQ(result.response->result.planned_trajectory.joint_trajectory.points[0].positions[0],.25);
  std::lock_guard<std::mutex> lock(mutex);
  EXPECT_NE(goals[0].goal_id,goals[1].goal_id);
  EXPECT_EQ(goals[0].goal,goals[1].goal);
  EXPECT_EQ(result_ids[2],goals[1].goal_id);
}
TEST_F(PlanningReplies, ExhaustionIsBoundedAndClientRemainsUsable) {
  result_reply=[](int n){return n>4;};
  const auto before=Client::Clock::now();
  auto result=client->plan(request(),{2,2,250ms},{});
  EXPECT_FALSE(result.response);EXPECT_FALSE(result.canceled);EXPECT_EQ(result.attempts,2);
  EXPECT_EQ(sends,2);EXPECT_EQ(reads,4);EXPECT_LT(Client::Clock::now()-before,3s);
  result=client->plan(request(),{2,2,250ms},{});
  EXPECT_TRUE(result.response);EXPECT_EQ(result.attempts,1);
}
TEST_F(PlanningReplies, CancelDuringMissingAcceptanceDoesNotWaitOrRetry) {
  accept_reply=[](int){return false;};
  const auto before=Client::Clock::now();
  auto result=client->plan(request(),{3,3,3s},[&]{return Client::Clock::now()-before>100ms;});
  EXPECT_TRUE(result.canceled);EXPECT_FALSE(result.response);EXPECT_EQ(sends,1);EXPECT_EQ(reads,0);
  EXPECT_LT(Client::Clock::now()-before,500ms);
}
TEST_F(PlanningReplies, CancelDuringMissingResultDoesNotResubmit) {
  result_reply=[](int){return false;};
  const auto before=Client::Clock::now();
  auto result=client->plan(request(),{3,3,3s},[&]{return Client::Clock::now()-before>200ms;});
  EXPECT_TRUE(result.canceled);EXPECT_FALSE(result.response);EXPECT_EQ(sends,1);EXPECT_EQ(reads,1);
  EXPECT_LT(Client::Clock::now()-before,600ms);
}
TEST_F(PlanningReplies, ExplicitRejectionDoesNotRetryOrFetchResult) {
  reject=true;auto result=client->plan(request(),{3,3,250ms},{});
  EXPECT_FALSE(result.response);EXPECT_EQ(result.reason,"goal_rejected");EXPECT_EQ(sends,1);EXPECT_EQ(reads,0);
}
TEST_F(PlanningReplies, UnknownGoalIsNotAcceptedAsSuccess) {
  unknown=true;auto result=client->plan(request(),{2,2,250ms},{});
  EXPECT_FALSE(result.response);EXPECT_EQ(sends,2);EXPECT_EQ(reads,4);
}
TEST(ProfileApproval, EarlyAndDuplicateRequestsAreRejected) {
  hb_robot_skills::ProfileApproval approval;
  EXPECT_FALSE(approval.request(true));EXPECT_FALSE(approval.decision);
  approval.present();EXPECT_TRUE(approval.request(true));EXPECT_EQ(approval.decision,true);
  EXPECT_FALSE(approval.request(false));EXPECT_EQ(approval.decision,true);
  approval.clear();EXPECT_FALSE(approval.request(true));
  approval.present();EXPECT_FALSE(approval.decision);EXPECT_TRUE(approval.request(false));
  EXPECT_EQ(approval.decision,false);
}
