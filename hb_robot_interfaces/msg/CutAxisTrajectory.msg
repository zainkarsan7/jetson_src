# Cut-only executable trajectory for diagnostics, never a motion command.
# All identities must match the inspection goal before projecting this path.
std_msgs/Header header
string cut_id
string plan_id
string feature_id
string tcp_link
uint64 execution_version
uint64 geometry_version
uint64 pose_version
moveit_msgs/RobotState start_state
moveit_msgs/RobotTrajectory trajectory
