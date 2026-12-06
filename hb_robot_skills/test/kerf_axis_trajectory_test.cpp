#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include "hb_robot_skills/kerf_axis_trajectory.hpp"

TEST(KerfAxisTrajectory, UsesExecutableJointsAndRejectsIncompleteOrWrongFrame) {
  auto u=urdf::parseURDF(R"(<robot name="test"><link name="base"/><link name="slide"/><link name="torch"/>
    <joint name="travel" type="prismatic"><parent link="base"/><child link="slide"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    <joint name="mount" type="fixed"><parent link="slide"/><child link="torch"/><origin xyz="0 0 0.01" rpy="0 0.47 0"/></joint></robot>)");
  auto s=std::make_shared<srdf::Model>();ASSERT_TRUE(s->initString(*u,R"(<robot name="test"><group name="arm"><chain base_link="base" tip_link="torch"/></group></robot>)"));
  auto model=std::make_shared<moveit::core::RobotModel>(u,s);
  hb_robot_interfaces::msg::CutAxisTrajectory record;record.plan_id="local_recut";record.feature_id="web";
  record.tcp_link="torch";record.header.frame_id="base";
  auto& jt=record.trajectory.joint_trajectory;jt.joint_names={"travel"};
  for(double x:{.02,.04}) {trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={x};jt.points.push_back(p);}
  const auto path=hb_robot_skills::kerfAxisTrajectory(record,model,"arm");
  EXPECT_EQ(path.plan,record.plan_id);EXPECT_EQ(path.feature,record.feature_id);ASSERT_EQ(path.tcp_poses.size(),2u);
  EXPECT_NEAR(path.tcp_poses.front().translation().x(),.02,1e-12);
  EXPECT_NEAR(path.tcp_poses.back().translation().x(),.04,1e-12);
  EXPECT_NEAR(path.tcp_poses.front().linear()(0,2),std::sin(.47),1e-12);
  record.header.frame_id="wrong";EXPECT_THROW(hb_robot_skills::kerfAxisTrajectory(record,model,"arm"),std::invalid_argument);
  record.header.frame_id="base";jt.joint_names.clear();
  EXPECT_THROW(hb_robot_skills::kerfAxisTrajectory(record,model,"arm"),std::invalid_argument);
}
