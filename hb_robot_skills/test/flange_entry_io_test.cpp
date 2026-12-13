#include <gtest/gtest.h>
#include "hb_robot_skills/motion/torch_controller.hpp"
#include <atomic>
#include <thread>
using namespace std::chrono_literals;
namespace {
struct EntryIO {
  rclcpp::Node::SharedPtr owner,device;
  rclcpp::executors::MultiThreadedExecutor executor;
  rclcpp::Service<ur_msgs::srv::SetIO>::SharedPtr service;
  rclcpp::Publisher<ur_msgs::msg::IOStates>::SharedPtr publisher;
  rclcpp::TimerBase::SharedPtr timer;
  std::unique_ptr<TorchController> torch;
  std::thread spin;
  std::atomic<bool> output{false},transfer{false},feedback{true};
  std::atomic<int> entry_events{0},fault_events{0};
  static int initialize(){if(!rclcpp::ok()){int argc=0;rclcpp::init(argc,nullptr);}return 0;}
  EntryIO(int = initialize()) {
    owner=std::make_shared<rclcpp::Node>("canned_entry_owner");
    device=std::make_shared<rclcpp::Node>("canned_entry_mock");
    service=device->create_service<ur_msgs::srv::SetIO>("/canned_test/set_io",
      [this](const ur_msgs::srv::SetIO::Request::SharedPtr request,ur_msgs::srv::SetIO::Response::SharedPtr response){
        output=request->state!=0;response->success=true;
      });
    publisher=device->create_publisher<ur_msgs::msg::IOStates>("/canned_test/io",10);
    timer=device->create_wall_timer(5ms,[this]{
      if(!feedback)return;
      ur_msgs::msg::IOStates msg;ur_msgs::msg::Digital pin;
      pin.pin=1;pin.state=output;msg.digital_out_states.push_back(pin);
      pin.pin=0;pin.state=transfer;msg.digital_in_states.push_back(pin);publisher->publish(msg);
    });
    TorchIOConfig config;config.io_topic="/canned_test/io";config.set_io_service="/canned_test/set_io";
    config.ignition_enabled=true;config.output_timeout_s=.2;
    torch=std::make_unique<TorchController>(*owner,config);
    torch->setEntryLossCallback([this]{++entry_events;torch->requestOutputOff();});
    torch->setFaultCallback([this](const std::string&){++fault_events;});
    executor.add_node(owner);executor.add_node(device);spin=std::thread([this]{executor.spin();});
    if(!wait([&]{return torch->hasFreshIO();})) {
      executor.cancel();spin.join();torch.reset();
      throw std::runtime_error("mock IO discovery");
    }
  }
  ~EntryIO(){executor.cancel();if(spin.joinable())spin.join();torch.reset();}
  template<class F> bool wait(F predicate,std::chrono::milliseconds timeout=2500ms) {
    const auto deadline=SteadyClock::now()+timeout;
    while(SteadyClock::now()<deadline){if(predicate())return true;std::this_thread::sleep_for(5ms);}return predicate();
  }
  bool begin() {
    if(torch->requestIgnition(1500ms)!=TorchCommandResult::CONFIRMED)return false;
    transfer=true;
    return torch->waitForArcTransfer(500ms)==TorchController::WaitResult::CONFIRMED && torch->markCutting();
  }
};
}
TEST(FlangeEntryIO, BackCutLossStopsWithoutTaskFaultButSecondLossIsOrdinaryFault) {
  EntryIO f;ASSERT_TRUE(f.begin());f.torch->armEntryArcLoss(true);f.transfer=false;
  ASSERT_TRUE(f.wait([&]{return f.entry_events==1;}));
  EXPECT_FALSE(f.torch->hasFault());EXPECT_EQ(f.fault_events,0);
  EXPECT_EQ(f.torch->requestShutdown(1500ms),TorchCommandResult::CONFIRMED);
  EXPECT_TRUE(f.torch->finishCut());EXPECT_FALSE(f.output);
  f.torch->armEntryArcLoss(false);ASSERT_TRUE(f.begin());f.transfer=false;
  ASSERT_TRUE(f.wait([&]{return f.torch->hasFault();}));
  EXPECT_EQ(f.torch->faultReason(),"arc lost during cut");EXPECT_EQ(f.entry_events,1);
}
TEST(FlangeEntryIO, FirmwareArcLossNeedsArmingAndFreshTransferLow) {
  EntryIO f;ASSERT_TRUE(f.begin());
  EXPECT_FALSE(f.torch->interruptEntryArcLoss());
  f.torch->armEntryArcLoss(true);EXPECT_FALSE(f.torch->interruptEntryArcLoss());
  f.transfer=false;
  ASSERT_TRUE(f.wait([&]{return f.torch->snapshot().transfer_detected==std::optional<bool>(false);}));
  EXPECT_TRUE(f.torch->interruptEntryArcLoss());EXPECT_EQ(f.entry_events,1);
  EXPECT_FALSE(f.torch->hasFault());
}
TEST(ResidualEntryIO, EachOfTwoArmedAttemptsStopsAndConfirmsOffWithoutGenericFault) {
  EntryIO f;
  for(int attempt=1;attempt<=2;++attempt) {
    ASSERT_TRUE(f.begin());f.torch->armEntryArcLoss(true);f.transfer=false;
    ASSERT_TRUE(f.wait([&]{return f.entry_events==attempt;}));
    EXPECT_FALSE(f.torch->hasFault());EXPECT_EQ(f.fault_events,0);
    f.torch->armEntryArcLoss(false);
    EXPECT_EQ(f.torch->requestShutdown(1500ms),TorchCommandResult::CONFIRMED);
    EXPECT_TRUE(f.torch->finishCut());EXPECT_FALSE(f.output);
  }
  EXPECT_EQ(f.entry_events,2); // The caller's two-attempt loop owns exhaustion.
}
TEST(FlangeEntryIO, CompletingBackCutDisarmsRetryBeforeForwardTraverse) {
  EntryIO f;ASSERT_TRUE(f.begin());f.torch->armEntryArcLoss(true);
  ASSERT_TRUE(f.torch->completeEntryBacktrack());f.transfer=false;
  ASSERT_TRUE(f.wait([&]{return f.torch->hasFault();}));
  EXPECT_EQ(f.entry_events,0);EXPECT_FALSE(f.torch->interruptEntryArcLoss());
}
TEST(FlangeEntryIO, ArmedBackCutStillFaultsOnStaleIO) {
  EntryIO f;ASSERT_TRUE(f.begin());f.torch->armEntryArcLoss(true);f.feedback=false;
  ASSERT_TRUE(f.wait([&]{return f.torch->hasFault();}));
  EXPECT_EQ(f.torch->faultReason(),"Torch IO lost feedback");EXPECT_EQ(f.entry_events,0);
  EXPECT_FALSE(f.torch->interruptEntryArcLoss());
}
TEST(FlangeEntryIO, UnrelatedFaultCannotBeConsumedAsEntryLoss) {
  EntryIO f;ASSERT_TRUE(f.begin());f.torch->armEntryArcLoss(true);
  f.torch->emergencyShutdown("external cancellation");f.transfer=false;
  EXPECT_FALSE(f.torch->interruptEntryArcLoss());EXPECT_TRUE(f.torch->hasFault());
  EXPECT_EQ(f.entry_events,0);EXPECT_EQ(f.torch->faultReason(),"external cancellation");
}
