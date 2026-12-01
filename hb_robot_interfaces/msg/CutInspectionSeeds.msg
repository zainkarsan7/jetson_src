# Candidate joint configurations only. Never authorize motion or reuse a cut collision scene.
std_msgs/Header header
string cut_id
string profile_name
string planning_group
uint64 geometry_version
uint64 pose_version
# Execution/scene versions deliberately do not gate reuse: every inspection
# checks actual camera framing and validates against its own scene and supervision.
# Once planning completes, planned features carry their selected cut endpoints;
# discarded IK branches are retained only as hints for unplanned features.
# Parallel arrays, one feature name per approach/retract joint state.
string[] features
sensor_msgs/JointState[] states
