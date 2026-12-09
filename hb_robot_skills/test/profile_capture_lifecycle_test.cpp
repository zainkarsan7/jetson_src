#include <gtest/gtest.h>
#include <hb_robot_skills/scoped_rgbd_reception.hpp>
#include <thread>
#include <future>
using namespace std::chrono_literals;
using Receiver=hb_perception::CroppedRGBDAcquisition;
template<class F> bool waitFor(F test) {
  const auto end=std::chrono::steady_clock::now()+4s;
  while(std::chrono::steady_clock::now()<end) {
    if(test()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return test();
}
TEST(ProfileCaptureLifecycle, NoIdleSubscriptionFreshCaptureAndExceptionCleanup) {
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("profile_capture_lifecycle_test");
  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id="world";transform.child_frame_id="camera";
  transform.transform.rotation.w=1.;
  ASSERT_TRUE(tf.setTransform(transform,"test",true));
  auto pub=node->create_publisher<Receiver::RGBDFrame>("/test/profile_rgbd",rclcpp::SensorDataQoS());
  std::unique_ptr<Receiver> receiver;
  EXPECT_EQ(pub->get_subscription_count(),0u);
  for(int cycle=0;cycle<2;++cycle) {
    {
      hb_robot_skills::ScopedRGBDReception active(receiver,node.get(),&tf,"world","/test/profile_rgbd");
      ASSERT_TRUE(waitFor([&]{return pub->get_subscription_count()==1;}));
      EXPECT_FALSE(receiver->latest());
      auto boundary=node->now();
      Receiver::RGBDFrame frame;
      frame.rgb.header.frame_id=frame.depth.header.frame_id=frame.camera_info.header.frame_id="camera";
      frame.rgb.width=frame.depth.width=frame.camera_info.width=4;
      frame.rgb.height=frame.depth.height=frame.camera_info.height=4;
      frame.rgb.encoding="bgra8";frame.depth.encoding="32FC1";
      frame.rgb.step=frame.depth.step=16;frame.rgb.data.resize(64);frame.depth.data.resize(64);
      frame.camera_info.k[0]=frame.camera_info.k[4]=10.;frame.camera_info.k[8]=1.;
      auto capture=std::async(std::launch::async,[&]{return receiver->acquireAfter(boundary,3s);});
      for(int n=0;n<25 && capture.wait_for(0s)!=std::future_status::ready;++n) {
        frame.rgb.header.stamp=frame.depth.header.stamp=frame.camera_info.header.stamp=node->now();
        pub->publish(frame);std::this_thread::sleep_for(50ms);
      }
      const auto observed=capture.get();
      ASSERT_TRUE(observed);EXPECT_GT(observed->stamp.nanoseconds(),boundary.nanoseconds());
    }
    EXPECT_FALSE(receiver);
    ASSERT_TRUE(waitFor([&]{return pub->get_subscription_count()==0;}));
  }
  try {
    hb_robot_skills::ScopedRGBDReception active(receiver,node.get(),&tf,"world","/test/profile_rgbd");
    ASSERT_TRUE(waitFor([&]{return pub->get_subscription_count()==1;}));
    throw std::runtime_error("simulate canceled/failed goal unwinding");
  } catch(const std::runtime_error&) {}
  EXPECT_FALSE(receiver);
  EXPECT_TRUE(waitFor([&]{return pub->get_subscription_count()==0;}));
  // No discovery wait: exercise cancel/destruction immediately after startup.
  for (int n=0;n<20;++n) {
    hb_robot_skills::ScopedRGBDReception active(receiver,node.get(),&tf,"world","/test/profile_rgbd");
  }
  EXPECT_FALSE(receiver);
  EXPECT_TRUE(waitFor([&]{return pub->get_subscription_count()==0;}));
  node.reset();rclcpp::shutdown();
}
