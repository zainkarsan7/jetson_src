#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "hb_robot_skills/inspection_action_result.hpp"
#include "hb_robot_skills/kerf_support_join.hpp"
#include <chrono>
#include <thread>

using Action=hb_robot_interfaces::action::InspectCut;
using namespace std::chrono_literals;
namespace {
std::shared_ptr<Action::Result> fullResult() {
  auto r=std::make_shared<Action::Result>();r->success=true;r->result_code=r->SUCCESS;
  r->viewpoints_requested=r->viewpoints_captured=1;r->measurement_strategy="laser_line";
  r->message="Inspection complete at saved feature station";
  r->kerf_cloud.data.resize(3*1024*1024,7);r->laser_profiles.resize(1);
  auto& e=r->evidence;e.registration_valid=true;e.use_kerf_support=true;e.cut_id="cut";
  e.required_segments={"web"};e.geometry_version=2;e.pose_version=3;e.execution_version=7;e.local_context_id="local";
  hb_robot_interfaces::msg::KerfIdentification id;
  id.cut_id=e.cut_id;id.feature_id="web";id.geometry_version=2;id.pose_version=3;id.local_context_id="local";
  id.inspection_id=42;id.frames=8;id.source_plan_id="actual";id.source_execution_version=7;
  id.acceptance_threshold=.8;id.laser_complete=true;
  for(int i=0;i<38;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/38.;b.s1=(i+1)/38.;
    b.process_coverage=b.gap_coverage=b.process_support=b.gap_support=1;b.verdict=b.KERF;
    if(i==22) {b.gap_coverage=b.gap_support=2./3.;b.verdict=b.UNKNOWN;}
    if(i==23) {b.process_support=0;b.verdict=b.NO_SUPPORT;}
    id.bins.push_back(b);
  }
  e.identifications={id};return r;
}
template<class Predicate> bool spinUntil(rclcpp::Executor& executor,Predicate done) {
  const auto deadline=std::chrono::steady_clock::now()+8s;
  while(!done() && std::chrono::steady_clock::now()<deadline) {
    executor.spin_some();std::this_thread::sleep_for(2ms);
  }
  return done();
}
}
TEST(InspectionActionResult, CompactReplyRetainsEvidenceAndRoundTrips) {
  auto result=fullResult();const auto expected=result->evidence;
  const auto payload=hb_robot_skills::compactInspectionReply(*result);
  EXPECT_EQ(payload.diagnostic_cloud_bytes,3u*1024*1024);EXPECT_EQ(payload.diagnostic_laser_profiles,1u);
  EXPECT_LT(payload.serialized_bytes,32u*1024);EXPECT_TRUE(result->kerf_cloud.data.empty());
  EXPECT_TRUE(result->laser_profiles.empty());EXPECT_EQ(result->evidence,expected);
  rclcpp::Serialization<Action::Result> serializer;rclcpp::SerializedMessage buffer;
  serializer.serialize_message(result.get(),&buffer);Action::Result decoded;
  serializer.deserialize_message(&buffer,&decoded);EXPECT_EQ(decoded,*result);
  EXPECT_EQ(hb_robot_skills::kerfRecutSummary(decoded.evidence),"web[s0=0.578947,s1=0.631579]");
}
TEST(InspectionActionResult, FirstAndRepeatGoalDeliverEvidenceAndRetainRecutDecision) {
  auto context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
  rclcpp::NodeOptions options;options.context(context);
  auto node=std::make_shared<rclcpp::Node>("inspection_reply_test",options);
  rclcpp::ExecutorOptions exec_options;exec_options.context=context;
  rclcpp::executors::SingleThreadedExecutor executor(exec_options);executor.add_node(node);
  using ServerHandle=rclcpp_action::ServerGoalHandle<Action>;
  std::shared_ptr<ServerHandle> accepted;
  auto server=rclcpp_action::create_server<Action>(node,"test_inspect_cut",
      [](const auto&,const auto&){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](const auto&){return rclcpp_action::CancelResponse::ACCEPT;},
      [&](std::shared_ptr<ServerHandle> handle){accepted=handle;});
  auto client=rclcpp_action::create_client<Action>(node,"test_inspect_cut");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  for(int attempt=0;attempt<2;++attempt) {
    accepted.reset();Action::Goal goal;goal.cut_id="cut";goal.required_segments={"web"};
    auto sent=client->async_send_goal(goal);
    ASSERT_TRUE(spinUntil(executor,[&]{return accepted && sent.wait_for(0s)==std::future_status::ready;}));
    auto handle=sent.get();ASSERT_TRUE(handle);
    auto result=fullResult();result->evidence.identifications[0].inspection_id=42+attempt;
    hb_robot_skills::compactInspectionReply(*result);
    // Exercise cached terminal results as well as an outstanding GetResult RPC.
    if(attempt==0) accepted->succeed(result);
    bool callback_received=false;
    auto delivered=client->async_get_result(handle,[&](const auto&){callback_received=true;});
    if(attempt==1) {executor.spin_some();accepted->succeed(result);}
    ASSERT_TRUE(spinUntil(executor,[&]{return callback_received && delivered.wait_for(0s)==std::future_status::ready;}));
    const auto reply=delivered.get();ASSERT_EQ(reply.code,rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_TRUE(reply.result);EXPECT_EQ(reply.result->evidence,result->evidence);
    EXPECT_TRUE(reply.result->kerf_cloud.data.empty());
    hb_robot::recovery::State state;state.geometry_version=2;state.pose_version=3;state.execution_version=7;
    state.scene_valid=state.workpiece_pose_valid=state.imu_stable=state.supervision_valid=true;
    const auto verdict=hb_robot::recovery::evaluateFeature(reply.result->evidence,state,"cut","web",7);
    EXPECT_EQ(verdict.status,state.RECUT_REQUIRED);EXPECT_EQ(verdict.residuals.size(),2u);
    EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(reply.result->evidence));
    EXPECT_EQ(hb_robot_skills::kerfRecutSummary(reply.result->evidence),"web[s0=0.578947,s1=0.631579]");
  }
  executor.remove_node(node);context->shutdown("test complete");
}
