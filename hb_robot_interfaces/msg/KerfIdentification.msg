std_msgs/Header header
uint64 inspection_id
string cut_id
string feature_id
string source_plan_id
string local_context_id
uint64 source_execution_version
uint64 geometry_version
uint64 pose_version
uint32 frames
uint32 dropped_frames
string identification
string process_status
float64 trace_fraction
float64 longest_trace_fraction
# Always NOT_ASSESSED. Operational support may nominate recut intervals; never verifies separation.
string through_thickness
string voltage_source
bool voltage_scoring_enabled
KerfIdentificationBin[] bins
float64 acceptance_threshold
bool laser_complete
bool process_complete
# Empty means legacy minimum for older/default-constructed evidence. These fields
# make the producer's scoring rule explicit to the BT and recorded diagnostics.
# Support indices are not calibrated probabilities or cut-through verification.
string support_policy
float64 gap_weight
# Length of the original inspected feature, after any web end clearance.
# Used only to consolidate executable repair intervals; raw bins stay unchanged.
float64 feature_length_m
