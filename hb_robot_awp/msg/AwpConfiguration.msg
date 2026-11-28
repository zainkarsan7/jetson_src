# Observed platform-marker pose expressed in the AWP-base-marker frame.
# Campaign metadata only; never grants motion authorization or changes TF.
std_msgs/Header header
string campaign_id
string reference_frame
string platform_frame
bool valid
bool complete
bool spread_available
string reason
uint32 requested_samples
uint32 accepted_samples
uint32 lookup_failures
uint32 rejected_samples
geometry_msgs/TransformStamped mean_transform
geometry_msgs/Vector3 translation_stddev_m
float64 rotation_rms_rad
geometry_msgs/TransformStamped[] samples
