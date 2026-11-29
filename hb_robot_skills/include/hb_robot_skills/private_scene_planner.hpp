#pragma once
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/conversions.h>
#include <map>

namespace hb_robot_skills {
// Per-worker persistent plugins. No PlanningSceneInterface writes or publication.
class PrivateScenePlanner {
public:
  using Group=moveit::planning_interface::MoveGroupInterface;
  explicit PrivateScenePlanner(rclcpp::Node::SharedPtr node):node_(std::move(node)) {}
  moveit::core::MoveItErrorCode plan(Group& group,Group::Plan& output,
      const planning_scene::PlanningSceneConstPtr& scene) {
    moveit_msgs::msg::MotionPlanRequest request;group.constructMotionPlanRequest(request);
    auto& pipeline=pipelines_[request.pipeline_id];
    if(!pipeline) {
      pipeline=std::make_shared<planning_pipeline::PlanningPipeline>(group.getRobotModel(),node_,request.pipeline_id);
      pipeline->displayComputedMotionPlans(false);
    }
    planning_interface::MotionPlanResponse response;
    if(!pipeline->generatePlan(scene,request,response) || !response.trajectory_ || response.trajectory_->empty())
      return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED);
    moveit::core::robotStateToRobotStateMsg(response.trajectory_->getFirstWayPoint(),output.start_state_);
    response.trajectory_->getRobotTrajectoryMsg(output.trajectory_);
    return response.error_code_;
  }
private:
  rclcpp::Node::SharedPtr node_;
  std::map<std::string,planning_pipeline::PlanningPipelinePtr> pipelines_;
};
} // namespace hb_robot_skills
