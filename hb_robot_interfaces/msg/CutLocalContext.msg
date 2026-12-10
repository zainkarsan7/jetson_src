# Private feature-local measurement. NEVER publish this as a WorkpieceReference,
# TF, or an authoritative planning-scene update.
std_msgs/Header header
string context_id
string source_plan_id
string cut_id
string feature_id
TaskState baseline
ProfileEstimate estimate
sensor_msgs/JointState station
geometry_msgs/Pose optical_pose
string camera_link
string optical_frame
geometry_msgs/Transform correction
bool localized
bool attitude_prior_used
uint32 observable_rank
float64 rms_m
float64 overlap
# Exact original station-to-home leg, checked again before use.
moveit_msgs/RobotState home_start
moveit_msgs/RobotTrajectory home_trajectory
# Explicit operator choice after a fit-quality rejection. localized stays false;
# correction is identity and estimate/station/routes remain the nominal ones.
bool nominal_fallback_approved
