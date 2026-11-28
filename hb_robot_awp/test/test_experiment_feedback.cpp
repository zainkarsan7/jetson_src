#include <gtest/gtest.h>
#include <cstdlib>
#include <future>
#include "hb_robot_awp/server.hpp"

// Exercise the real watchdog and approval callbacks in an isolated ROS domain.
// Never initialize MoveGroup: these tests cannot submit robot motion.
class ExperimentFeedbackTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    setenv("ROS_DOMAIN_ID", "232", 1);
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override {
    node_=std::make_shared<AwpExcitationServer>(true);
    ASSERT_FALSE(node_->initialized_.load());
    ASSERT_FALSE(node_->move_group_);
    node_->execute_motion_=true;
    node_->k4a_required_=false;
    node_->busy_.store(true);
    node_->approval_pending_=true;
    seed(false);
    executor_.add_node(node_);
  }
  void TearDown() override {
    node_->stop_.store(true);
    node_->busy_.store(false);
    node_->motion_active_.store(false);
    executor_.remove_node(node_);
    node_.reset();
  }
  void seed(bool joint_fresh) {
    std::lock_guard<std::mutex> lock(node_->mutex_);
    const auto tick=Clock::now();
    for(size_t i=0;i<2;++i) {
      node_->imu_[i].samples.clear();
      node_->imu_[i].samples.push_back({tick,{0,0,9.81,0,0,0}});
    }
    node_->joint_received_=joint_fresh ? tick : tick-600ms;
  }
  void pump(bool joint_fresh, std::chrono::milliseconds duration=180ms) {
    const auto end=Clock::now()+duration;
    while(Clock::now()<end) {
      seed(joint_fresh);
      executor_.spin_some();
      std::this_thread::sleep_for(10ms);
    }
  }
  bool stopped() const {return node_->stop_.load();}
  bool pending() const {return node_->approval_pending_;}
  bool approved() const {return node_->approved_;}
  bool rejected() const {return node_->rejected_;}
  bool active() const {return node_->motion_active_.load();}
  void exerciseMotion(bool fresh, bool throw_after=false) {
    AwpExcitationServer::MotionExecutionScope active(node_->motion_active_);
    pump(fresh);
    if(throw_after) throw std::runtime_error("Simulated execution exception");
  }
  bool approveRequest(bool value, bool joint_fresh) {
    auto client=node_->create_client<Approval>("/cut_pose_experiment/approve_motion");
    EXPECT_TRUE(client->wait_for_service(2s));
    auto request=std::make_shared<Approval::Request>();request->approve=value;
    auto future=client->async_send_request(request);
    const auto end=Clock::now()+2s;
    while(future.wait_for(0ms)!=std::future_status::ready && Clock::now()<end)
      pump(joint_fresh,10ms);
    if(future.wait_for(0ms)!=std::future_status::ready) {ADD_FAILURE()<<"Approval reply timeout";return false;}
    return future.get()->accepted;
  }
  bool exerciseIdleWait() {
    auto future=std::async(std::launch::async,[this] {
      return node_->waitForJointFeedback("test phase=idle");
    });
    const bool held=future.wait_for(80ms)==std::future_status::timeout;
    seed(true);
    const bool returned=future.wait_for(1s)==std::future_status::ready;
    if(!returned) node_->stop_.store(true);
    const bool result=future.get();
    return held && returned && result;
  }
  std::shared_ptr<AwpExcitationServer> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(ExperimentFeedbackTest, StaleJointFeedbackKeepsIdleApprovalPending) {
  pump(false);
  EXPECT_FALSE(stopped());EXPECT_TRUE(pending());EXPECT_FALSE(rejected());
  EXPECT_FALSE(approveRequest(true,false));
  EXPECT_FALSE(stopped());EXPECT_TRUE(pending());EXPECT_FALSE(approved());EXPECT_FALSE(rejected());
  EXPECT_TRUE(approveRequest(true,true));EXPECT_TRUE(approved());
}
TEST_F(ExperimentFeedbackTest, SameStalenessStillStopsAnActiveExecution) {
  exerciseMotion(false);
  EXPECT_TRUE(stopped());EXPECT_FALSE(active());
}
TEST_F(ExperimentFeedbackTest, ExecutionExceptionCannotLeaveWatchdogInMotionPhase) {
  EXPECT_THROW(exerciseMotion(true,true),std::runtime_error);
  EXPECT_FALSE(active());
  pump(false);
  EXPECT_FALSE(stopped());EXPECT_TRUE(pending());
}
TEST_F(ExperimentFeedbackTest, IdleWaitResumesOnFreshFeedbackWithoutEndingCampaign) {
  EXPECT_TRUE(exerciseIdleWait());EXPECT_FALSE(stopped());
}
TEST_F(ExperimentFeedbackTest, OperatorCanRejectWhileJointFeedbackIsMissing) {
  EXPECT_TRUE(approveRequest(false,false));EXPECT_TRUE(rejected());
}
