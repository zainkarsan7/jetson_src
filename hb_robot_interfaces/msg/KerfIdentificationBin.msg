float64 s0
float64 s1
uint8 INSUFFICIENT_DATA=0
uint8 NO_TRACE_SUPPORT=1
uint8 RGB_TRACE=2
uint8 RGBD_TRACE=3
# Geometry-led location classes; neither asserts a measured width or cut-through.
uint8 DEPTH_TRACE=4
uint8 DEPTH_EDGE_CANDIDATE=5
uint8 classification
float64 trace_offset_m
float64 rgb_contrast
float64 rgb_support_fraction
float64 rgb_depth_support_fraction
float64 local_depth_response_m
float64 depth_gradient
uint32 usable_rgb_frames
uint32 usable_depth_frames
float64 missing_depth_fraction
uint32 process_samples
uint32 arc_samples
float64 arc_fraction
uint32 voltage_samples
float64 voltage_support
# A configurable support index, NOT a calibrated probability of a kerf/cut-through.
float64 support_score
# Operational support, never through-thickness proof. NaN means unavailable.
uint8 UNKNOWN=0
uint8 KERF=1
uint8 NO_SUPPORT=2
uint8 verdict
float64 process_support
float64 gap_support
float64 combined_support
float64 process_coverage
float64 gap_coverage
string reason
bool trace_located
