std_msgs/Header header
string cut_id
string plan_id
string feature_id
uint64 execution_version
uint64 geometry_version
uint64 pose_version
bool arm_cut_requested
bool truncated
# Bounded diagnostic record. This does not control torch/height/motion.
KerfProcessSample[] samples
# Complete lifecycle metadata; truncated/missing telemetry remains unavailable.
bool attempt_finished
bool motion_finished
CutInterval[] attempted_intervals
geometry_msgs/Pose cut_pose
geometry_msgs/Point feature_start
geometry_msgs/Point feature_end
geometry_msgs/Vector3 feature_inward
bool feature_geometry_valid
