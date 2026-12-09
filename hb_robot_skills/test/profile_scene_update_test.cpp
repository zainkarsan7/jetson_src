#include <gtest/gtest.h>
#include "hb_robot_skills/profile_scene_update.hpp"
#include <atomic>
#include <limits>
#include <mutex>

using namespace std::chrono_literals;
using Update=hb_robot_skills::ProfileSceneUpdate;
using Object=moveit_msgs::msg::CollisionObject;
using Apply=moveit_msgs::srv::ApplyPlanningScene;
using Get=moveit_msgs::srv::GetPlanningScene;

namespace {
Object spheres() {
  Object object;object.header.frame_id="world";object.id="inspection_workpiece";
  object.pose.orientation.w=1;object.operation=object.ADD;
  shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={0.012};
  for(int i=0;i<3;++i) {
    object.primitives.push_back(sphere);
    geometry_msgs::msg::Pose p;p.orientation.w=1;p.position.x=.1*i;p.position.y=.5;
    object.primitive_poses.push_back(p);
  }
  return object;
}
class SceneRetry : public ::testing::Test {
protected:
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr owner;
  std::unique_ptr<hb_robot::IsolatedCallbackNode> server;
  std::unique_ptr<Update> update;
  rclcpp::Service<Apply>::SharedPtr apply_service;
  rclcpp::Service<Get>::SharedPtr get_service;
  std::atomic<int> applications{0}, reads{0};
  std::mutex mutex;
  Object stored;
  std::vector<Object> submitted;
  std::function<bool(int)> reply=[](int){return true;};
  std::function<bool(int)> store=[](int){return true;};
  bool answer_reads=true, reject_apply=false;

  void SetUp() override {
    context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
    rclcpp::NodeOptions options;options.context(context).use_global_arguments(false).enable_rosout(false);
    owner=std::make_shared<rclcpp::Node>("profile_scene_test",options);
    server=std::make_unique<hb_robot::IsolatedCallbackNode>(*owner,"_fake_moveit");
    // Deferred response deliberately permits a lost reply without blocking the
    // fake MoveIt executor. The production client must verify or retry it.
    apply_service=server->node().create_service<Apply>("/apply_planning_scene",
        [this](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Apply::Request> request) {
          const int count=++applications;
          {
            std::lock_guard<std::mutex> lock(mutex);
            submitted.push_back(request->scene.world.collision_objects.at(0));
            if(store(count)) stored=submitted.back();
          }
          if(reply(count)) {Apply::Response response;response.success=!reject_apply;apply_service->send_response(*header,response);}
        });
    get_service=server->node().create_service<Get>("/get_planning_scene",
        [this](std::shared_ptr<rmw_request_id_t> header,std::shared_ptr<Get::Request>) {
          ++reads;
          if(!answer_reads) return;
          Get::Response response;
          {std::lock_guard<std::mutex> lock(mutex);if(!stored.id.empty()) response.scene.world.collision_objects.push_back(stored);}
          get_service->send_response(*header,response);
        });
    server->start();
  }
  void startClient() {
    update=std::make_unique<Update>(*owner);
    // Discovery only. The owner's executor is intentionally never spun: a
    // blocked diagnostics/action executor must not prevent scene RPC replies.
    auto probe=owner->create_client<Apply>("/apply_planning_scene");
    ASSERT_TRUE(probe->wait_for_service(5s));
    std::this_thread::sleep_for(300ms);
  }
  void TearDown() override {
    update.reset();server->stop();apply_service.reset();get_service.reset();server.reset();
    owner.reset();context->shutdown("test finished");
  }
};
}

TEST(ProfileSceneGeometry, RejectsStaleGeometryAndAcceptsEquivalentObjectOrigin) {
  const auto a=spheres();auto b=a;
  b.header.stamp.sec=123;b.header.frame_id="/world";
  EXPECT_TRUE(hb_robot_skills::sameInspectionSpheres(a,b));
  b.pose.position.x=.01;
  for(auto& p:b.primitive_poses) p.position.x-=.01;
  EXPECT_TRUE(hb_robot_skills::sameInspectionSpheres(a,b));
  b.primitive_poses.back().position.y+=.001;
  EXPECT_FALSE(hb_robot_skills::sameInspectionSpheres(a,b));
  b=a;b.primitives.front().dimensions[0]=.013;
  EXPECT_FALSE(hb_robot_skills::sameInspectionSpheres(a,b));
  b=a;b.header.frame_id="ur10e_base";
  EXPECT_FALSE(hb_robot_skills::sameInspectionSpheres(a,b));
  b=a;b.primitive_poses[0].position.x=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(hb_robot_skills::sameInspectionSpheres(a,b));
}

TEST_F(SceneRetry, ReplyWorksWithoutSpinningOwnerExecutor) {
  startClient();auto result=update->apply(spheres(),{3,500ms},{});
  EXPECT_TRUE(result.confirmed);EXPECT_EQ(result.reason,"apply_reply");
  EXPECT_EQ(applications,1);EXPECT_EQ(reads,0);
}

TEST_F(SceneRetry, LostReplyVerifiesExactAppliedObjectWithoutResending) {
  reply=[](int){return false;};startClient();
  auto result=update->apply(spheres(),{3,500ms},{});
  EXPECT_TRUE(result.confirmed);EXPECT_EQ(result.reason,"exact_scene_readback");
  EXPECT_EQ(applications,1);EXPECT_EQ(reads,1);
}

TEST_F(SceneRetry, StaleObjectDoesNotConfirmButIdenticalRetrySucceeds) {
  stored=spheres();stored.primitive_poses.back().position.y+=.01;
  reply=[](int n){return n>1;};store=reply;startClient();
  auto result=update->apply(spheres(),{3,500ms},{});
  EXPECT_TRUE(result.confirmed);EXPECT_EQ(result.attempts,2);EXPECT_EQ(applications,2);
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_EQ(submitted.size(),2u);EXPECT_EQ(submitted[0],submitted[1]);
}

TEST_F(SceneRetry, ExhaustionIsBoundedAndNextUpdateStillWorks) {
  reply=[](int n){return n>2;};store=reply;answer_reads=false;startClient();
  const auto before=Update::Clock::now();
  auto result=update->apply(spheres(),{2,500ms},{});
  EXPECT_FALSE(result.confirmed);EXPECT_EQ(result.attempts,2);
  EXPECT_LT(Update::Clock::now()-before,3s);
  EXPECT_EQ(applications,2);EXPECT_EQ(reads,2);
  result=update->apply(spheres(),{2,500ms},{});
  EXPECT_TRUE(result.confirmed);EXPECT_EQ(result.attempts,1);
}

TEST_F(SceneRetry, RejectedApplyChecksSceneThenRetries) {
  reject_apply=true;store=[](int){return false;};startClient();
  auto result=update->apply(spheres(),{2,500ms},{});
  EXPECT_FALSE(result.confirmed);EXPECT_EQ(applications,2);EXPECT_EQ(reads,2);
  EXPECT_NE(result.reason.find("apply_rejected"),std::string::npos);
}

TEST_F(SceneRetry, CancellationInterruptsReplyWaitAndDoesNotRetry) {
  reply=[](int){return false;};startClient();
  const auto before=Update::Clock::now();
  auto result=update->apply(spheres(),{3,3s},[&]{return Update::Clock::now()-before>100ms;});
  EXPECT_FALSE(result.confirmed);EXPECT_EQ(result.reason,"canceled");
  EXPECT_LT(Update::Clock::now()-before,500ms);EXPECT_EQ(applications,1);EXPECT_EQ(reads,0);
}
