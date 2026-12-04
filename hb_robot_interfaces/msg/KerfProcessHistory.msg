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
