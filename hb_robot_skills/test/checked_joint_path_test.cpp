#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include "hb_robot_skills/motion/checked_joint_path.hpp"

using hb_robot_skills::motion::checkedJointPath;

class CheckedJointPathTest : public ::testing::Test {
protected:
  planning_scene::PlanningScenePtr scene;
  void SetUp() override {
    auto urdf=urdf::parseURDF(R"(
      <robot name="path"><link name="base"/><link name="tip">
      <collision><geometry><sphere radius="0.02"/></geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/>
      <axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="10" velocity="1"/>
      </joint></robot>)");
    ASSERT_TRUE(urdf);
    auto srdf=std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf,R"(
      <robot name="path"><group name="arm"><joint name="slide"/></group></robot>)"));
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
    scene=std::make_shared<planning_scene::PlanningScene>(model);
    scene->getCurrentStateNonConst().setToDefaultValues();
  }
  moveit_msgs::msg::RobotTrajectory path(std::initializer_list<double> values) const {
    moveit_msgs::msg::RobotTrajectory t;t.joint_trajectory.joint_names={"slide"};
    for(double q:values) {trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={q};t.joint_trajectory.points.push_back(p);}
    return t;
  }
  void obstacle(double x) {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id="base";object.id="workpiece";object.operation=object.ADD;
    shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={.02,.1,.1};
    geometry_msgs::msg::Pose pose;pose.position.x=x;pose.orientation.w=1;
    object.primitives.push_back(box);object.primitive_poses.push_back(pose);
    ASSERT_TRUE(scene->processCollisionObjectMsg(object));
  }
};

TEST_F(CheckedJointPathTest, CollisionBetweenClearEndpointsRejectsCandidate) {
  obstacle(0);std::string why;
  EXPECT_TRUE(checkedJointPath(path({-.5}),scene,"arm",why));
  EXPECT_TRUE(checkedJointPath(path({.5}),scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({-.5,.5}),scene,"arm",why));
  EXPECT_NE(why.find("collision"),std::string::npos);
  EXPECT_NE(why.find("workpiece"),std::string::npos);
  EXPECT_NE(why.find("tip"),std::string::npos);
}
TEST_F(CheckedJointPathTest, SceneChangeInvalidatesPreviouslyClearPath) {
  std::string why;auto p=path({-.5,.5});
  EXPECT_TRUE(checkedJointPath(p,scene,"arm",why));
  obstacle(0);EXPECT_FALSE(checkedJointPath(p,scene,"arm",why));
}
TEST_F(CheckedJointPathTest, StationaryHoldChecksCollisionAndBounds) {
  std::string why;obstacle(0);
  EXPECT_TRUE(checkedJointPath(path({.5}),scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({0}),scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({2.1}),scene,"arm",why));
  EXPECT_NE(why.find("joint_bounds"),std::string::npos);
}
TEST_F(CheckedJointPathTest, RejectsMalformedPathsAndWrongJointNames) {
  std::string why;auto p=path({.5});p.joint_trajectory.joint_names={"unknown"};
  EXPECT_FALSE(checkedJointPath(p,scene,"arm",why));
  p=path({.5});p.joint_trajectory.points.front().positions.clear();
  EXPECT_FALSE(checkedJointPath(p,scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({NAN}),scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({}),scene,"arm",why));
  EXPECT_FALSE(checkedJointPath(path({.5}),{},"arm",why));
}

TEST_F(CheckedJointPathTest, HoldRefreshesStaleCollidingTransforms) {
  obstacle(0);std::string why;
  auto state=scene->getCurrentState();state.setVariablePosition("slide",0);state.update();
  state.setVariablePosition("slide",.5);
  ASSERT_TRUE(state.dirtyCollisionBodyTransforms());
  EXPECT_TRUE(hb_robot_skills::motion::checkedStationaryState(state,scene,"arm",why));
  EXPECT_FALSE(state.dirtyCollisionBodyTransforms());
  EXPECT_DOUBLE_EQ(state.getVariablePosition("slide"),.5);
}
TEST_F(CheckedJointPathTest, HoldRefreshDoesNotConcealRealCollision) {
  obstacle(0);std::string why;
  auto state=scene->getCurrentState();state.setVariablePosition("slide",.5);state.update();
  state.setVariablePosition("slide",0);
  ASSERT_TRUE(state.dirtyCollisionBodyTransforms());
  EXPECT_FALSE(hb_robot_skills::motion::checkedStationaryState(state,scene,"arm",why));
  EXPECT_NE(why.find("tip"),std::string::npos);
  EXPECT_NE(why.find("workpiece"),std::string::npos);
  EXPECT_NE(why.find("depth_mm="),std::string::npos);
}
