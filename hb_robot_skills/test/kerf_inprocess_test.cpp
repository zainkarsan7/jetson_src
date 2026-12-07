#include <gtest/gtest.h>
#include "hb_robot_skills/kerf_inprocess.hpp"
#include "hb_robot_skills/kerf_support_join.hpp"
#include "hb_robot_skills/inspection_output_queue.hpp"
#include <hb_robot_interfaces/recovery.hpp>
#include <cmath>
#include <future>
#include <algorithm>
#include <array>
#include <sensor_msgs/msg/compressed_image.hpp>

TEST(KerfOutput, SlowSubscriberCannotBlockInferenceAndOnlyLatestSnapshotWaits) {
  std::promise<void> entered,release,done;
  auto released=release.get_future().share();
  std::atomic<int> received{-1};
  hb_robot_skills::InspectionOutputQueue output(rclcpp::get_logger("output_queue_test"));
  output.post("blocked",[&]{entered.set_value();released.wait();});
  entered.get_future().wait();
  const auto began=std::chrono::steady_clock::now();
  for(int i=0;i<1000;++i) output.post("image",[&,i]{received=i;done.set_value();});
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count(),1.);
  release.set_value();
  EXPECT_EQ(done.get_future().wait_for(std::chrono::seconds(2)),std::future_status::ready);
  EXPECT_EQ(received.load(),999);
}

TEST(KerfInProcess, WorkerOwnsInferenceAndNoCutMergesIntoFullResidual) {
  rclcpp::init(0,nullptr);
  auto options=rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("kerf_inference_module_path",std::string(KERF_TEST_SOURCE_PATH)+"/scripts"),
    rclcpp::Parameter("kerf_identification_config",std::string(KERF_TEST_SOURCE_PATH)+"/config/kerf_identification.yaml")});
  auto node=std::make_shared<rclcpp::Node>("kerf_owned_inference_test",options);
  {
    hb_robot_skills::KerfInProcess core(*node);
    hb_robot_interfaces::msg::KerfObservation ob;
    ob.header.frame_id="world";ob.header.stamp.sec=20;ob.inspection_id=42;
    ob.cut_id="cut";ob.feature_name="web";ob.source_plan_id="plan";
    ob.source_execution_version=5;ob.geometry_version=2;ob.pose_version=3;
    ob.cut_pose.orientation.w=1.;ob.feature_start.x=-.04;ob.feature_end.x=.04;ob.feature_inward.y=-1.;
    ob.camera_pose.header.frame_id="world";ob.camera_pose.child_frame_id="rgb";
    ob.camera_pose.transform.translation.y=.3;
    ob.camera_pose.transform.rotation.x=ob.camera_pose.transform.rotation.w=std::sqrt(.5);
    ob.camera_info.header.frame_id="rgb";ob.camera_info.width=320;ob.camera_info.height=240;
    ob.camera_info.k={300,0,160,0,300,120,0,0,1};
    ob.rgb.header.frame_id=ob.depth.header.frame_id="rgb";
    ob.rgb.width=ob.depth.width=320;ob.rgb.height=ob.depth.height=240;
    ob.rgb.encoding="rgb8";ob.rgb.step=960;ob.rgb.data.assign(320*240*3,180);
    ob.depth.encoding="16UC1";ob.depth.step=640;ob.depth.data.resize(320*240*2);
    for(size_t i=0;i<ob.depth.data.size();i+=2) {ob.depth.data[i]=44;ob.depth.data[i+1]=1;}
    auto history=std::make_shared<hb_robot_interfaces::msg::KerfProcessHistory>();
    history->header.frame_id="world";history->header.stamp.sec=1;history->cut_id="cut";
    history->plan_id="plan";history->feature_id="web";history->execution_version=5;
    history->geometry_version=2;history->pose_version=3;history->feature_geometry_valid=true;
    history->attempt_finished=true;history->arm_cut_requested=false;
    history->cut_pose=ob.cut_pose;history->feature_start=ob.feature_start;history->feature_end=ob.feature_end;
    history->feature_inward=ob.feature_inward;
    hb_robot_interfaces::msg::CutInterval interval;interval.segment_id="web";interval.s0=0;interval.s1=1;
    history->attempted_intervals={interval};ob.attempted_intervals={interval};
    core.history(history);
    // Exercise the actual action-worker threading boundary, without an executor
    // or an identifier node. The owner was initialized on the main thread.
    auto future=std::async(std::launch::async,[&]{return core.observe(ob);});
    auto result=future.get();
    EXPECT_EQ(result.frames,1u);EXPECT_EQ(result.identification,"NO_SUPPORT");
    EXPECT_TRUE(hb_robot_skills::kerfObservationProcessed(result,ob));
    for(const auto& b:result.bins) EXPECT_EQ(b.verdict,b.NO_SUPPORT);
    EXPECT_EQ(core.observe(ob).frames,1u);
    hb_robot::recovery::Evidence evidence;evidence.use_kerf_support=true;evidence.registration_valid=true;
    evidence.cut_id="cut";evidence.geometry_version=2;evidence.pose_version=3;evidence.execution_version=5;
    evidence.required_segments={"web"};evidence.identifications={result};
    hb_robot::recovery::State state;state.geometry_version=2;state.pose_version=3;state.execution_version=5;
    state.scene_valid=state.workpiece_pose_valid=state.imu_stable=state.supervision_valid=true;
    const auto verdict=hb_robot::recovery::evaluate(evidence,state,"cut");
    EXPECT_TRUE(hb_robot::recovery::repairRequired(verdict.status));
    const auto intervals=hb_robot::recovery::repairIntervals(verdict.residuals);
    ASSERT_EQ(intervals.size(),1u);EXPECT_EQ(intervals[0].s0,0.);EXPECT_EQ(intervals[0].s1,1.);
    EXPECT_TRUE(hb_robot_skills::kerfStationRecutRequired(evidence));
    ob.header.stamp.sec=21;ob.depth.width=319;
    EXPECT_THROW(core.observe(ob),std::runtime_error);
  }
  node.reset();rclcpp::shutdown();
}

TEST(KerfInProcess, FullSizeFramesWithOverlaySubscribers) {
  rclcpp::init(0,nullptr);
  auto options=rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("kerf_inference_module_path",std::string(KERF_TEST_SOURCE_PATH)+"/scripts"),
    rclcpp::Parameter("kerf_identification_config",std::string(KERF_TEST_SOURCE_PATH)+"/config/kerf_identification.yaml")});
  auto node=std::make_shared<rclcpp::Node>("kerf_overlay_regression_test",options);
  std::array<unsigned,4> received{};
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr> subscriptions;
  const std::array<std::string,4> topics={"/kerf_identification/pixel_overlay/compressed",
      "/inspect_cut_server/diagnostics/pixel_overlay/compressed","/kerf_identification/strip/compressed",
      "/inspect_cut_server/diagnostics/depth_residual/compressed"};
  for(size_t i=0;i<topics.size();++i)
    subscriptions.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(topics[i],
        rclcpp::QoS(1).best_effort().transient_local(),[&,i](sensor_msgs::msg::CompressedImage::ConstSharedPtr m){
          EXPECT_GT(m->data.size(),100u);++received[i];
        }));
  {
    hb_robot_skills::KerfInProcess core(*node);
    const auto matched_until=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(std::chrono::steady_clock::now()<matched_until &&
        std::any_of(subscriptions.begin(),subscriptions.end(),[](const auto& s){return !s->get_publisher_count();})) {
      rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    for(const auto& s:subscriptions) EXPECT_GT(s->get_publisher_count(),0u);
    hb_robot_interfaces::msg::KerfObservation ob;
    ob.header.frame_id="world";ob.inspection_id=43;ob.cut_id="cut";ob.feature_name="web";
    ob.source_plan_id="plan";ob.source_execution_version=5;ob.geometry_version=2;ob.pose_version=3;
    ob.cut_pose.orientation.w=1.;ob.feature_start.x=-.04;ob.feature_end.x=.04;ob.feature_inward.y=-1.;
    ob.camera_pose.header.frame_id="world";ob.camera_pose.child_frame_id="rgb";
    ob.camera_pose.transform.translation.y=.3;
    ob.camera_pose.transform.rotation.x=ob.camera_pose.transform.rotation.w=std::sqrt(.5);
    ob.camera_info.header.frame_id="rgb";ob.camera_info.width=1280;ob.camera_info.height=720;
    ob.camera_info.k={1200,0,640,0,900,360,0,0,1};
    ob.rgb.header.frame_id=ob.depth.header.frame_id="rgb";
    ob.rgb.width=ob.depth.width=1280;ob.rgb.height=ob.depth.height=720;
    ob.rgb.encoding="rgb8";ob.rgb.step=1280*3;ob.rgb.data.assign(1280*720*3,180);
    ob.depth.encoding="16UC1";ob.depth.step=1280*2;ob.depth.data.resize(1280*720*2);
    for(size_t i=0;i<ob.depth.data.size();i+=2) {ob.depth.data[i]=44;ob.depth.data[i+1]=1;}
    for(unsigned frame=1;frame<=3;++frame) {
      ob.header.stamp.sec=20+frame;ob.rgb.header.stamp=ob.depth.header.stamp=ob.header.stamp;
      auto future=std::async(std::launch::async,[&]{return core.observe(ob);});
      const auto result=future.get();EXPECT_EQ(result.frames,frame);
      const auto delivered_until=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      while(std::chrono::steady_clock::now()<delivered_until &&
          std::any_of(received.begin(),received.end(),[&](unsigned n){return n<frame;})) {
        rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      for(auto n:received) EXPECT_GE(n,frame);
    }
  }
  subscriptions.clear();node.reset();rclcpp::shutdown();
}
