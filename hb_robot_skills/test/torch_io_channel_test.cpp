#include <gtest/gtest.h>
#include "hb_robot_skills/torch_io_channel.hpp"
#include "hb_robot_skills/motion/torch_controller.hpp"
#include <atomic>
#include <thread>
using namespace std::chrono_literals;
namespace {
struct Fixture {
  rclcpp::Node::SharedPtr owner,device;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Service<ur_msgs::srv::SetIO>::SharedPtr service;
  std::thread thread;
  std::atomic<int> calls{0},delay{120};
  std::atomic<bool> success{true};
  std::unique_ptr<hb_robot_skills::TorchIOChannel> channel;
  static int initialize(){if(!rclcpp::ok()){int argc=0;rclcpp::init(argc,nullptr);}return 0;}
  Fixture(int = initialize()) {
    owner=std::make_shared<rclcpp::Node>("io_owner_not_spinning");
    device=std::make_shared<rclcpp::Node>("mock_io_service");
    service=device->create_service<ur_msgs::srv::SetIO>("/test_torch_io",
      [this](const ur_msgs::srv::SetIO::Request::SharedPtr,ur_msgs::srv::SetIO::Response::SharedPtr response){
        ++calls;std::this_thread::sleep_for(std::chrono::milliseconds(delay.load()));response->success=success.load();
      });
    channel=std::make_unique<hb_robot_skills::TorchIOChannel>(*owner,"/test_torch_io",10);
    executor.add_node(device);thread=std::thread([this]{executor.spin();});
    if(!channel->client->wait_for_service(3s)) throw std::runtime_error("mock service discovery failed");
  }
  ~Fixture(){channel.reset();executor.cancel();if(thread.joinable())thread.join();}
};
}
TEST(TorchIOChannel, RepliesProgressWithoutAnyParentExecutorAndOffBurstIsCoalesced) {
  Fixture f;bool reused=false;
  const auto request=f.channel->send(1,false,1500ms,reused);ASSERT_FALSE(reused);
  for(int i=0;i<20;++i) {EXPECT_EQ(f.channel->send(1,false,1500ms,reused),request);EXPECT_TRUE(reused);}
  EXPECT_EQ(f.channel->send(1,true,1500ms,reused),nullptr);
  ASSERT_EQ(request->future.wait_for(800ms),std::future_status::ready);
  EXPECT_TRUE(request->future.get()->success);EXPECT_EQ(f.calls.load(),1);
  // Parent node has never spun: neither its callback groups nor middleware
  // work on its executor can be needed to receive this service response.
}
TEST(TorchIOChannel, RealServiceDelayRemainsLateAndCannotCompleteANewCommand) {
  Fixture f;f.delay=350;bool reused=false;
  const auto old=f.channel->send(1,false,100ms,reused);
  EXPECT_EQ(old->future.wait_for(100ms),std::future_status::timeout);
  f.channel->abandon(old);
  const auto next=f.channel->send(1,false,1500ms,reused);EXPECT_FALSE(reused);EXPECT_NE(next->id,old->id);
  EXPECT_EQ(next->future.wait_for(150ms),std::future_status::timeout);
  ASSERT_EQ(next->future.wait_for(1s),std::future_status::ready);
  EXPECT_TRUE(next->future.get()->success);EXPECT_EQ(f.calls.load(),2);
}
TEST(TorchIOChannel, PendingCacheExpiresWithoutQueueingEveryStopCaller) {
  Fixture f;f.delay=250;bool reused=false;
  const auto old=f.channel->send(1,false,80ms,reused);
  std::this_thread::sleep_for(90ms);
  const auto next=f.channel->send(1,false,1500ms,reused);EXPECT_FALSE(reused);EXPECT_NE(next->id,old->id);
  for(int i=0;i<10;++i) EXPECT_EQ(f.channel->send(1,false,1500ms,reused),next);
  ASSERT_EQ(next->future.wait_for(1s),std::future_status::ready);EXPECT_EQ(f.calls.load(),2);
}

TEST(TorchIOChannel, FreshIdleOffDoesNotBypassAnOutstandingOffAcknowledgement) {
  Fixture f;f.channel.reset();f.delay=700;
  struct Spin {
    rclcpp::executors::SingleThreadedExecutor executor;std::thread thread;
    explicit Spin(const rclcpp::Node::SharedPtr& node) {executor.add_node(node);thread=std::thread([this]{executor.spin();});}
    ~Spin(){executor.cancel();if(thread.joinable())thread.join();}
  };
  TorchIOConfig config;config.io_topic="/test_torch_feedback";config.set_io_service="/test_torch_io";config.ignition_enabled=true;
  TorchController torch(*f.owner,config);Spin spin(f.owner);
  auto publisher=f.device->create_publisher<ur_msgs::msg::IOStates>(config.io_topic,10);
  ur_msgs::msg::IOStates feedback;ur_msgs::msg::Digital pin;pin.pin=1;pin.state=false;
  feedback.digital_out_states.push_back(pin);pin.pin=0;feedback.digital_in_states.push_back(pin);
  const auto until=SteadyClock::now()+3s;
  while(!torch.hasFreshIO()&&SteadyClock::now()<until){publisher->publish(feedback);std::this_thread::sleep_for(10ms);}
  ASSERT_TRUE(torch.hasFreshIO());
  // This controller owns a new DDS context, so discovery of its service
  // client is independent of the channel created by Fixture.
  const auto discovery_until=SteadyClock::now()+3s;
  // A real ON output requires an OFF transaction even while the controller
  // state is IDLE. Restoring fresh OFF feedback must not erase its pending ACK.
  feedback.digital_out_states[0].state=true;
  while(f.calls.load()==0&&SteadyClock::now()<discovery_until) {
    publisher->publish(feedback);torch.requestOutputOff();std::this_thread::sleep_for(20ms);
  }
  ASSERT_GT(f.calls.load(),0); // Prove an OFF request is actually outstanding.
  feedback.digital_out_states[0].state=false;
  for(int i=0;i<5;++i){publisher->publish(feedback);std::this_thread::sleep_for(10ms);}
  EXPECT_EQ(torch.requestShutdown(100ms),TorchCommandResult::REQUEST_FAILED);
  EXPECT_TRUE(torch.hasFreshIO());EXPECT_TRUE(torch.hasFault());
}

TEST(TorchIOChannel, FreshIdleOffDoesNotDispatchRedundantStopTransactions) {
  Fixture f;f.channel.reset();
  TorchIOConfig config;config.io_topic="/test_idle_feedback";config.set_io_service="/test_torch_io";config.ignition_enabled=true;
  TorchController torch(*f.owner,config);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(f.owner);
  auto publisher=f.device->create_publisher<ur_msgs::msg::IOStates>(config.io_topic,10);
  ur_msgs::msg::IOStates feedback;ur_msgs::msg::Digital pin;pin.pin=1;pin.state=false;
  feedback.digital_out_states.push_back(pin);pin.pin=0;feedback.digital_in_states.push_back(pin);
  const auto until=SteadyClock::now()+3s;
  while(!torch.hasFreshIO()&&SteadyClock::now()<until){publisher->publish(feedback);executor.spin_some();std::this_thread::sleep_for(10ms);}
  ASSERT_TRUE(torch.hasFreshIO());
  for(int i=0;i<20;++i)torch.requestOutputOff();
  EXPECT_EQ(torch.requestShutdown(100ms),TorchCommandResult::CONFIRMED);
  EXPECT_FALSE(torch.hasFault());EXPECT_EQ(f.calls.load(),0);
}

TEST(TorchIOChannel, RejectedOffBlocksOnUntilANewOffIsAcknowledged) {
  Fixture f;f.success=false;bool reused=false;
  const auto bad=f.channel->send(1,false,1500ms,reused);
  ASSERT_EQ(bad->future.wait_for(1s),std::future_status::ready);
  EXPECT_TRUE(f.channel->hasUnconfirmedOff());EXPECT_EQ(f.channel->send(1,true,1500ms,reused),nullptr);
  f.success=true;const auto good=f.channel->send(1,false,1500ms,reused);
  ASSERT_EQ(good->future.wait_for(1s),std::future_status::ready);
  EXPECT_FALSE(f.channel->hasUnconfirmedOff());
}

namespace {
// Local mock only: no hardware service or production ROS domain is used.
struct ShutdownFixture {
  Fixture f;
  std::unique_ptr<TorchController> torch;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<ur_msgs::msg::IOStates>::SharedPtr publisher;
  std::thread spin,feedback;
  std::atomic<bool> stop{false};
  std::atomic<int> transfer_low_after_ms{300};
  std::atomic<bool> publish_after_request{true};
  explicit ShutdownFixture(double freshness=1.0) {
    f.channel.reset();
    TorchIOConfig config;config.io_topic="/test_shutdown_feedback";
    config.set_io_service="/test_torch_io";config.output_timeout_s=freshness;
    torch=std::make_unique<TorchController>(*f.owner,config);
    executor.add_node(f.owner);spin=std::thread([this]{executor.spin();});
    publisher=f.device->create_publisher<ur_msgs::msg::IOStates>(config.io_topic,10);
    feedback=std::thread([this]{
      std::optional<SteadyClock::time_point> requested;
      while(!stop.load()) {
        if(f.calls.load()>0 && !requested) requested=SteadyClock::now();
        if(!requested || publish_after_request.load()) {
          ur_msgs::msg::IOStates message;ur_msgs::msg::Digital pin;
          pin.pin=1;pin.state=false;message.digital_out_states.push_back(pin);
          pin.pin=0;pin.state=!requested || SteadyClock::now()-*requested<
              std::chrono::milliseconds(transfer_low_after_ms.load());
          message.digital_in_states.push_back(pin);publisher->publish(message);
        }
        std::this_thread::sleep_for(5ms);
      }
    });
    const auto until=SteadyClock::now()+3s;
    while(!torch->hasFreshIO() && SteadyClock::now()<until)std::this_thread::sleep_for(10ms);
    // Let the controller's independent service participant finish discovery.
    std::this_thread::sleep_for(150ms);
  }
  ~ShutdownFixture(){
    stop=true;if(feedback.joinable())feedback.join();
    executor.cancel();if(spin.joinable())spin.join();torch.reset();
  }
};
}

TEST(TorchShutdown, DelayedTransferLowCompletesWithinOriginalOffDeadline) {
  ShutdownFixture f;ASSERT_TRUE(f.torch->hasFreshIO());
  const auto started=SteadyClock::now();
  EXPECT_EQ(f.torch->requestShutdown(1500ms),TorchCommandResult::CONFIRMED);
  EXPECT_GE(SteadyClock::now()-started,250ms);
  EXPECT_LT(SteadyClock::now()-started,1500ms);
  EXPECT_TRUE(f.torch->finishCut());EXPECT_FALSE(f.torch->hasFault());
  EXPECT_EQ(f.f.calls.load(),1);
}

TEST(TorchShutdown, TransferHighConsumesRemainingDeadlineNotANewTimeout) {
  ShutdownFixture f;f.f.delay=200;f.transfer_low_after_ms=450;
  const auto started=SteadyClock::now();
  EXPECT_EQ(f.torch->requestShutdown(350ms),TorchCommandResult::FEEDBACK_TIMEOUT);
  EXPECT_LT(SteadyClock::now()-started,450ms);
  EXPECT_TRUE(f.torch->hasFault());EXPECT_FALSE(f.torch->finishCut());
}

TEST(TorchShutdown, StaleFeedbackDoesNotSucceedWhileWaitingForTransfer) {
  ShutdownFixture f(.08);f.f.delay=5;f.publish_after_request=false;
  EXPECT_EQ(f.torch->requestShutdown(500ms),TorchCommandResult::IO_LOST);
  EXPECT_TRUE(f.torch->hasFault());EXPECT_FALSE(f.torch->finishCut());
}

TEST(TorchShutdown, ConfirmedLowFeedbackDoesNotClearAnExistingFault) {
  ShutdownFixture f;
  f.torch->emergencyShutdown("test existing fault");
  EXPECT_EQ(f.torch->requestShutdown(1500ms),TorchCommandResult::CONFIRMED);
  EXPECT_TRUE(f.torch->hasFault());EXPECT_FALSE(f.torch->finishCut());
}
