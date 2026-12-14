# Baumer mounting tilt sanity check

Edit `urdf/baumer_mount_calibration.yaml` in hb_robot_description. Both values are degrees and default to zero.
The existing CAD mount is retained as `baumer_cad_link`; its corrected measuring frame remains `baumer_link`.
The correction pivots about the same measuring origin. It changes no camera, torch or arm joint transform.

- `calibration_tilt_deg`: rotation about CAD local +Y, within the X/Z laser sheet. Positive turns forward +X towards -Z.
- `calibration_cross_tilt_deg`: rotation about +Z (the laser line), perpendicular to that sheet. Positive turns +X towards +Y.
- If both are set, the fixed-joint rotation is Rz(cross) Ry(tilt). Vary one at a time for interpretation.

`/baumer/live_monitor` contains `surface_angle_rad`, `distance_m`, `valid` and the query/reply stamps.
The monitor reports one measured surface angle, not a full 3-D orientation or a calibrated mounting correction.
Do not automatically negate its angle or subtract it from the reported data. Rough surfaces can affect it.
This patch sends no commands to the sensor and leaves FLEX MOUNT and all verdict/watchdog settings untouched.

No C++ build is required. After editing, reload all consumers of the robot model together: robot bringup /
robot_state_publisher, MoveGroup, and skills; restart BT for fresh plans. Do not keep saved plans across a
mount-calibration change. RViz's live-model launcher must fetch the refreshed robot model too.
Changing the file does not update already-running nodes. All launches use the same YAML by default.
For offline xacro tests only, `baumer_calibration_file:=/absolute/path.yaml` selects a temporary file.
Revert the calibration by setting both values to 0.0 and reloading the same model consumers.
