# Optional pre-cut route cache. Never authorizes motion. Consumers match context,
# geometry, mount and planning parameters, then revalidate current collision scenes.
std_msgs/Header header
string context_id
string feature_id
string planning_signature
sensor_msgs/JointState station
moveit_msgs/RobotState[] starts
moveit_msgs/RobotTrajectory[] legs
float64 cross_track_offset_m
float64 standoff_m
