#pragma once
#include <string>
#include <cstddef>
namespace hb_robot_task_planner {
// Only a planning-only failure with a retained queue is resumable. Physical
// containment and unchanged authority are still required by the session loop.
inline bool residualPlanningCheckpoint(const std::string& action,bool preparing,
    bool active,std::size_t remaining,bool uncertain,bool interrupted) {
  return action=="PlanRecut" && preparing && active && remaining>0 && !uncertain && !interrupted;
}
}
