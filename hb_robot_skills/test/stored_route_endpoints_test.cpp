#include <gtest/gtest.h>
#include "hb_robot_skills/motion/stored_route_endpoints.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include <limits>
using namespace hb_robot_skills::motion;

namespace {
const std::vector<std::string> names={"pan","lift","elbow","wrist1","wrist2","wrist3"};
const std::vector<double> station={-1.7947299679997784,-.017249572449158358,-1.3349193008065467,-.9072482449952152,1.5369250568990327,.3930484420989748};
const std::vector<double> home={-2.488839513344,-3.000570050029,2.119527843622,.145909525467,1.880068670248,-.7002260959};
moveit_msgs::msg::RobotTrajectory recordedRoute() {
  moveit_msgs::msg::RobotTrajectory result;auto& t=result.joint_trajectory;t.joint_names=names;
  trajectory_msgs::msg::JointTrajectoryPoint p;p.positions=station;t.points.push_back(p);
  p.positions={-2.488744651402448,-3.0005785204440443,2.1195637554558675,.14585825864799418,1.8800007144771442,-.7001358239965652};
  p.time_from_start.sec=20;t.points.push_back(p);return result;
}
}
TEST(StoredRouteEndpoints, AcceptsRecordedHomeGoalToleranceWithoutChangingPath) {
  const auto route=recordedRoute();std::string detail;
  EXPECT_TRUE(checkStoredRouteEndpoints(route,names,station,home,detail))<<detail;
  EXPECT_NE(detail.find("end_joint=pan"),std::string::npos);
  EXPECT_NE(detail.find("predicate=endpoints_match"),std::string::npos);
}
TEST(StoredRouteEndpoints, ReversedSavedRouteUsesTheSameTolerance) {
  std::string detail;const auto reverse=reverseStoppedTrajectory(recordedRoute());
  EXPECT_TRUE(checkStoredRouteEndpoints(reverse,names,home,station,detail))<<detail;
}
TEST(StoredRouteEndpoints, RejectsWrongHomeAndReportsActualExpectedJoint) {
  auto route=recordedRoute();route.joint_trajectory.points.back().positions[1]+=.01;std::string detail;
  EXPECT_FALSE(checkStoredRouteEndpoints(route,names,station,home,detail));
  EXPECT_NE(detail.find("end_joint=lift"),std::string::npos);
  EXPECT_NE(detail.find("end_expected_rad="),std::string::npos);
}
TEST(StoredRouteEndpoints, RejectsWrongStationAndDoesNotWrapTurns) {
  auto route=recordedRoute();route.joint_trajectory.points.front().positions[5]+=2*M_PI;std::string detail;
  EXPECT_FALSE(checkStoredRouteEndpoints(route,names,station,home,detail));
  EXPECT_NE(detail.find("start_joint=wrist3"),std::string::npos);
}
TEST(StoredRouteEndpoints, ChecksNamesRatherThanArrayOrder) {
  auto route=recordedRoute();auto& t=route.joint_trajectory;
  std::reverse(t.joint_names.begin(),t.joint_names.end());
  for(auto& p:t.points) std::reverse(p.positions.begin(),p.positions.end());
  std::string detail;EXPECT_TRUE(checkStoredRouteEndpoints(route,names,station,home,detail))<<detail;
}
TEST(StoredRouteEndpoints, RejectsMissingDuplicateAndNonfiniteData) {
  auto route=recordedRoute();std::string detail;
  route.joint_trajectory.joint_names[0]="wrist1";
  EXPECT_FALSE(checkStoredRouteEndpoints(route,names,station,home,detail));
  route=recordedRoute();route.joint_trajectory.points[0].positions.pop_back();
  EXPECT_FALSE(checkStoredRouteEndpoints(route,names,station,home,detail));
  route=recordedRoute();route.joint_trajectory.points.back().positions[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(checkStoredRouteEndpoints(route,names,station,home,detail));
}
