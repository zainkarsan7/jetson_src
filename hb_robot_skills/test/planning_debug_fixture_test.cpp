#include "hb_robot_skills/planning_debug_fixture.hpp"
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <gtest/gtest.h>
#include <unistd.h>
using namespace hb_robot_skills::debug_fixture;
TEST(PlanningFixture, RoundtripPreservesCameraCalibration) {
  const auto file=std::filesystem::temp_directory_path()/("camera_fixture_"+std::to_string(getpid())+".cdr");
  sensor_msgs::msg::CameraInfo msg;msg.header.frame_id="rgb_optical";msg.width=1280;msg.height=720;
  msg.k={910,0,640,0,911,360,0,0,1};msg.d={.1,-.2,.001,.002,.3};msg.distortion_model="rational_polynomial";
  write(file,msg);const auto got=read<sensor_msgs::msg::CameraInfo>(file);
  EXPECT_EQ(got,msg);std::filesystem::remove(file);
}
TEST(PlanningFixture, MissingAndEmptyInputsFail) {
  const auto file=std::filesystem::temp_directory_path()/("missing_fixture_"+std::to_string(getpid())+".cdr");
  EXPECT_THROW(read<std_msgs::msg::String>(file),std::runtime_error);
  {std::ofstream out(file);}
  EXPECT_THROW(read<std_msgs::msg::String>(file),std::runtime_error);std::filesystem::remove(file);
}
TEST(PlanningFixture, EventsEscapeNewlinesAndQuotes) {
  EXPECT_EQ(quoted("line\n\"joint\"\\next"),"\"line\\n\\\"joint\\\"\\\\next\"");
}
