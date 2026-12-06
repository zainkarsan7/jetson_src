builtin_interfaces/Time stamp
builtin_interfaces/Time joint_stamp
builtin_interfaces/Time io_stamp
geometry_msgs/Point tcp_position
# Actual FK, not elapsed-time interpolation along a planned path.
bool position_valid
bool io_valid
bool output_on
bool transfer
bool cutting_state
bool analog_valid
uint8 analog_domain
float64 analog_input_value
bool arc_voltage_valid
float64 arc_voltage_v
# Measured torch axis toward the surface (-tool Z), in header world frame.
geometry_msgs/Vector3 torch_axis
