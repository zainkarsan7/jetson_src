#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include "hb_robot_skills/inspection_home.hpp"

TEST(InspectionHome, SelectsRequestedNamedJointsAndRejectsMissingOrInvalidStates) {
  const auto urdf = urdf::parseURDF(R"(<robot name="test"><link name="base"/><link name="tip"/>
    <joint name="joint" type="revolute"><parent link="base"/><child link="tip"/>
    <axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint></robot>)");
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf, R"(<robot name="test"><group name="arm"><joint name="joint"/></group>
    <group_state name="inspection_home" group="arm"><joint name="joint" value="0"/></group_state>
    <group_state name="web_home" group="arm"><joint name="joint" value="0.75"/></group_state>
    <group_state name="bad_home" group="arm"><joint name="joint" value="3"/></group_state></robot>)"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  EXPECT_NO_THROW(hb_robot_skills::validateInspectionHome(model, "arm", "inspection_home"));
  EXPECT_NO_THROW(hb_robot_skills::validateInspectionHome(model, "arm", "web_home"));
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  ASSERT_TRUE(state.setToDefaultValues("arm", "web_home"));
  EXPECT_DOUBLE_EQ(state.getVariablePosition("joint"), 0.75);
  EXPECT_THROW(hb_robot_skills::validateInspectionHome(model, "arm", "typo"), std::invalid_argument);
  EXPECT_THROW(hb_robot_skills::validateInspectionHome(model, "arm", "bad_home"), std::invalid_argument);
  EXPECT_THROW(hb_robot_skills::validateInspectionHome(model, "missing_group", "web_home"), std::invalid_argument);
}
