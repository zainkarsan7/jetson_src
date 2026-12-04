# header.stamp is HOST reply completion, NOT a sensor exposure timestamp.
# Width is a scalar; frame_id does not make it a 3-D edge position.
std_msgs/Header header
builtin_interfaces/Time request_stamp
uint64 sequence
uint8 measurement_type
string measurement_name
float64 value_m
float64 raw_value_mm
bool valid
uint8 VALID=0
uint8 LOW_SIGNAL=1
uint8 NO_EDGE=2
uint8 LOW_SIGNAL_NO_EDGE=3
uint8 NO_SIGNAL=4
uint8 PROTOCOL_ERROR=255
uint8 quality
string quality_text
int16 sensor_error_code
float64 round_trip_ms
