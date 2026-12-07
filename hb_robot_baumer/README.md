# Baumer OXE7 RS485 acquisition

Standalone ROS 2 Humble package for the OXE7.E25T-LB3E.SIMD.7AI. It publishes scalar measurements and health diagnostics. It does not command robot motion, participate in supervision, or issue kerf verdicts.

## What this sensor exposes

The documented interface returns the selected edge/width/gap measurement and quality, rather than a raw profile point cloud. The device specifies a **2 mm minimum gap**, distinct from its 30–50 µm measurement resolution. Its working distance is 150–250 mm. Performance specifications use standardized white targets; steel kerfs need an empirical detection test. See the [Baumer datasheet](https://media.baumer.com/Baumer_OXE7.E25T-LB3E.SIMD.7AI_EN_20210105_DS.pdf).

The node implements Baumer's ASCII request/reply protocol, not Modbus. See the [official protocol](https://media.baumer.com/mamfile_1583906.pdf). Serial ownership disables panel editing and fixes the analogue/switch/alarm outputs to their serial-control states. Clean shutdown releases ownership. After an unplug or lost reply, release cannot be guaranteed until communication returns and the node exits cleanly, or the sensor is power-cycled. No EEPROM store, factory reset, baud/address change or FlexMount recalibration commands are sent.

## Connect and build

Power the sensor from its specified **15–28 VDC supply**; USB powers the adapter, not the sensor. Use an RS485 adapter, not RS232 or TTL serial. Follow the datasheet's M12 pin diagram and the adapter's differential/common wiring instructions. Confirm its direction-control and local-echo behavior. Connect USB to the computer running this node; WSL additionally needs the USB device attached to Linux.

Copy this package into the workspace's `src`, then:

```bash
cd ~/ros2_pac_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/hb_robot_baumer --ignore-src -r -y
colcon build --packages-select hb_robot_baumer
source install/setup.bash
ros2 launch hb_robot_baumer baumer.launch.py
```

The supplied YAML defaults to `/dev/ttyUSB0` at **57600 baud**. A plain launch uses
these values. Explicit `port:=...` and `baud_rate:=...` arguments still override
them, including a `/dev/serial/by-id/...` path for a stable adapter name.
Match the baud rate and address to the sensor settings. For permission errors,
check membership in `dialout` and log in again after adding it. Use one RS485 master.

The launch file accepts `config:=/absolute/path/baumer.yaml`. Copy the supplied YAML to adjust serial settings, address, adapter behavior, monitor rate or optional settings. Empty/default `port` and `baud_rate` launch arguments inherit the selected YAML; explicit serial arguments override it. Other launch arguments override their corresponding YAML values. Parameters are read-only while running.

## Topics and timing

| Topic | Contents |
|---|---|
| `/baumer/measurement` | Selected scalar in metres, raw mm, validity, quality, error, sequence, request/reply stamps and latency |
| `/baumer/live_monitor` | Separate angle/distance query, default 1 Hz |
| `/baumer/diagnostics` | Connection, achieved reply/valid rates, reply age, invalid counts, latency, timeout/reconnect and TF counters |
| `/baumer/device_info` | Latched JSON identity, saved setting 0, and acknowledged volatile overrides |
| `/baumer/sensor_pose` | Optional sensor pose in `target_frame` at the measurement's host reply time |

Measurements, monitor and pose use best-effort depth 10; diagnostics are reliable, and device info is reliable/transient-local. Invalid measurements retain their raw value and quality but publish `value_m=NaN`, never a fabricated zero gap. A serial timeout publishes no recycled measurement and starts a fresh connection session. The protocol has no transaction identifier, so reconnection includes a cooldown and input drain.

```bash
ros2 topic hz /baumer/measurement
ros2 topic echo /baumer/measurement --once --qos-reliability best_effort
ros2 topic echo /baumer/diagnostics --once
ros2 topic echo /baumer/device_info --once --qos-durability transient_local
```

Start with 50 queries/s. Measure useful valid replies before increasing the rate. The device's 125–500 Hz internal rate is not a promise of that rate over request/reply serial. There is no exposure timestamp or acquisition counter: sequence numbers count host replies, and repeated values cannot establish whether a new internal sample was acquired. Filtering and exposure can also add delay. Exact host-stamp TF lookup avoids silently substituting the latest transform, but cannot remove this sensor timing uncertainty. Initial tests should be stationary.

Optional `precision=-1`, `object_mode=-1`, and `min_edge_height_mm=-1.0` preserve those settings. Explicit overrides are volatile and may remain after unlocking until power-cycle; they are not restored on exit. Device info reports **saved setting 0**, not a guaranteed readback of all current volatile state. Existing FOV and FlexMount remain in effect. Gap depth/edge height is a different criterion from lateral gap width. Stop the node before changing settings on the display.

Most USB adapters switch direction in hardware: leave `use_kernel_rs485=false`. Set `local_echo=true` only for an adapter that echoes transmitted bytes; setter acknowledgements otherwise look identical to local echoes. Kernel RTS direction switching is optional and adapter-dependent.

## Mounting and TF

Define `baumer_link` at a documented, measured sensor datum. Add its transform to the URDF, or use this launch file's optional static publisher. Do not publish both. The package does not guess the mounting offset or optical axes.

Enable `publish_mount_tf:=true` with `parent_frame:=YOUR_MOUNT_LINK` and **all six** measured values: `mount_x`, `mount_y`, `mount_z` in metres and `mount_roll`, `mount_pitch`, `mount_yaw` in radians. Set `target_frame:=world` (or the intended robot-base frame) to enable timestamped sensor poses. Without an existing TF or explicit measured mounting values, leave TF publication disabled.

```bash
ros2 run tf2_ros tf2_echo world baumer_link
```

This locates the **sensor**, not the gap endpoints. A gap width alone has no 3-D position. The separate live-monitor distance is not a synchronized depth for the gap. Spatial mapping would need a calibrated measuring-line convention and edge/centre measurements with their timing validated; no synthetic `LaserScan` or `PointCloud2` is produced.

## First stationary kerf test

1. Mount securely, start around 200 mm from the surface, and place the laser line across the slot rather than along it. First use an independently measured slot comfortably above 2 mm and verify the display agrees with ROS.
2. Test known 1, 1.5, 2, 2.5 and 3 mm slots, plus an uncut control. Keep unrelated edges outside the selected measuring field. Collect at least 100 replies per condition and record valid fraction, mean width, spread and error against the measured slot.
3. Repeat the useful cases on the actual steel finish, at the intended incidence angles and several distances. Include the oblique web view. A missing/invalid result near or below 2 mm is **not evidence of an uncut bridge**.
4. Once stationary behavior is established, validate the mounting datum and timing before mapping readings during motion. Detection of an opening is local evidence, not proof of separation along the whole cut.

For a small recording without camera streams:

```bash
ros2 bag record -s mcap \
  /baumer/measurement /baumer/live_monitor /baumer/diagnostics \
  /baumer/device_info /baumer/sensor_pose /tf /tf_static
```

## Software validation

`python3 -m unittest discover -s test -v` exercises framing, checksums, fragmented replies, quality, sentinel handling, errors, local echo, unit conversion and timeout isolation without ROS. `colcon test --packages-select hb_robot_baumer` runs the same tests. The optional `test/ros_serial_smoke.py` uses a Linux pseudo-terminal and isolated ROS domain; it never opens physical serial hardware.
