# AWP tilt experiment and kerf diagnostics

This package is independent of `hb_robot_skills`. It contains the supplied generic
joint-excitation campaign, a cutting-posture campaign, and a passive attitude
estimator. It does not apply compensation to cutting trajectories or publish
platform authorization. The two MPU6050s are on the robot base; the K4A IMU is
on the arm/tool. The workpiece is supported
separately, so base attitude changes can change the relative cutting geometry.

## Build and running services

Copy the entire `hb_robot_awp` directory into your ROS workspace `src`. The kerf
and scheduling changes also require the supplied `hb_robot_interfaces`,
`hb_robot_skills`, task-planner header, and bringup changes. Rebuild generated
interfaces before their consumers, and source the resulting overlay in every
terminal:

```bash
colcon build --packages-select hb_robot_interfaces hb_robot_awp hb_robot_skills hb_robot_task_planner hb_robot_bringup
source install/setup.bash
```

For the experiment, run the robot driver/controllers, robot_state_publisher,
MoveGroup with the current collision scene, both IMU bridges, and the K4A driver
when its experiment input is enabled and required. Do not run a
cutting BT or another motion-commanding experiment concurrently. The standalone
campaign does not require a committed workpiece; it observes TaskState faults if
TaskState is present. Stop it with its own stop service, not a task-session service.
Keep the cutting process disabled. No experiment starts automatically on launch.

The default is preview only. The entire campaign is planned before motion and
requires one approval of the combined preview. That approval covers every
repetition and return; settling pauses remain between trials. There are no
automatic retries or automatic returns after failure. The MoveIt planner and
joint feedback remain in use.

## Cutting-specific experiment

Define these SRDF group states for `manipulator`: `inspection_home`, `cut_forward`,
`cut_down`, `cut_up`. The node validates that they exist. These are named robot
configurations, not newly invented Cartesian cutting poses. Add other
representative, reviewed cutting configurations to `nominal_targets` in the YAML.

The sequence is:

1. Compute the initial home move and all posture/return legs for every repetition.
   Each leg starts from the predicted endpoint of the preceding planned leg.
2. Publish one combined `/cut_pose_experiment/display_planned_path` trajectory for RViz playback.
   No motion occurs unless the whole sequence plans successfully.
3. Approve once, then move to inspection_home and observe the stationary baseline.
4. Execute the stored posture and home-return trajectories in order, settling and
   recording measurements after each leg. No further approvals or joint
   perturbations occur in this mode.

```bash
# Preview the complete campaign without moving or recording settled trials.
ros2 launch hb_robot_awp experiment.launch.py mode:=cut execute_motion:=false
ros2 service call /cut_pose_experiment/start std_srvs/srv/Trigger '{}'

# After ending the preview node, launch the execution session deliberately:
ros2 launch hb_robot_awp experiment.launch.py mode:=cut execute_motion:=true
ros2 service call /cut_pose_experiment/start std_srvs/srv/Trigger '{}'

# Once CAMPAIGN_PLAN_READY / APPROVAL_REQUIRED is printed, scrub the combined
# /cut_pose_experiment/display_planned_path in RViz, then approve the ENTIRE campaign once:
ros2 service call /cut_pose_experiment/approve_motion hb_robot_interfaces/srv/ApproveMotion '{approve: true}'
ros2 service call /cut_pose_experiment/stop std_srvs/srv/Trigger '{}'
```

In RViz, set the existing **Trajectory Preview â†’ Trajectory Topic** to
`/cut_pose_experiment/display_planned_path` and **Interrupt Display** to `true`.
For the generic node use `/awp_excitation_server/display_planned_path` instead.
The shared `/display_planned_path` also receives MoveGroup's individual planning
results and previews from other skills, which can replace the campaign preview.
The experiment therefore publishes the complete sequence only on its private topic.
The recorder script includes both private preview topics.

If RViz was opened after planning, redisplay the cached complete campaign with:

```bash
ros2 service call /cut_pose_experiment/preview_campaign std_srvs/srv/Trigger '{}'
```

This service only republishes the stored display message: it does not replan,
approve, execute, or reset the campaign. The cache is cleared when a new campaign
starts and populated only after all legs have planned. `CAMPAIGN_PLAN_READY` prints
the resolved preview topic, leg count and combined waypoint count.

Approval covers the exact stored legs in the displayed campaign. There is no
replanning after approval. Fresh feedback and the actual start position are
checked before each leg. A start mismatch, failed movement, stop or failed
settling check ends the campaign; a subsequent start computes a new campaign
requiring its own approval. The RViz playback concatenates motion times; actual
execution additionally pauses for observation and sensor-dependent settling.
Defaults: velocity 0.05, acceleration 0.01,
six seconds of observation, bounded settling timeout. These are experiment
settings, not validated platform motion limits. Review the collision environment
again if it changes while waiting for approval or during the experiment; stop
and start a new campaign if the environment has changed.

For the original generic campaign use `mode:=generic`. Its services are
`/awp_excitation_server/start`, `/awp_excitation_server/approve_motion`, and
`/awp_excitation_server/stop`. It requires `excitation_home`; each joint's positive
and negative perturbations, speed variants, repetitions and returns are all
included in the same combined planning/approval policy. Its config is
`config/hb_robot_awp.yaml`.

## Velocity, acceleration and repetition sweep

Both nodes accept `acceleration_scales` as a list. A nonempty list overrides
`acceleration_scale`; when absent or empty, the existing scalar is used. Both
velocity and acceleration scaling values must be finite and in `(0, 0.5]`.
These are MoveIt scaling factors, not acceleration values in physical units.
The settings and `repetitions` are startup-only: edit your existing parameter
file and restart the experiment node, retaining your custom named targets.

For example, inside your existing `ros__parameters` block:

```yaml
velocity_scales: [0.05, 0.10]
acceleration_scales: [0.01, 0.02]
repetitions: 3
```

This runs all four combinations, not pairwise matching by list index. In cutting
mode the order is velocity, acceleration, repetition, then each named posture;
each posture returns home and settles before the next one. The outward and return
legs use the same velocity/acceleration pair. Initial home positioning uses the
lowest velocity and acceleration in the lists. With three postures this example
produces 36 posture measurements and 73 legs including initial home. All legs
are computed and previewed before the single campaign approval. Planning time
and preview size grow with the number of combinations and repetitions.

The generic campaign also sweeps every combination for each joint and sign.
Initial nominal positioning uses the lowest scaling values. Plan, motion,
settling and completion events identify the pair used, so recordings can separate
the trials. The existing repetition limit of 1â€“5 and motion watchdogs remain.

Earlier cutting-mode code used only the first `velocity_scales` entry; cutting
mode now honors the full velocity list as well as the acceleration list.

## One configuration snapshot per campaign

Enable this optional metadata capture in your existing experiment YAML:

```yaml
configuration_snapshot_enabled: true
configuration_reference_frame: innomaker_aruco_105  # marker fixed to AWP base
configuration_platform_frame: innomaker_aruco_110   # marker fixed to platform
configuration_samples: 10                         # set 1 for a single snapshot
configuration_timeout_s: 3.0
configuration_max_age_s: 0.5
```

The `crane_cam` detector must publish both dynamic marker transforms through
`innomaker_optical_frame` on the same ROS domain. With the camera on another host,
`ROS_LOCALHOST_ONLY=0` permits network communication; `ROS_DOMAIN_ID` must also
match. The experiment does not start or stop that external camera/detector.

After the initial inspection-home movement and settling, the campaign remains
stationary for this bounded capture before the first test posture. The generic
campaign captures after its first nominal baseline. The TF listener exists only
during capture, with no continuous attitude tracking or new TF broadcasts.

TF2 resolves `lookupTransform(105, 110, latest common time)`: platform marker
coordinates expressed in base-marker coordinates. Equivalently,
`T_105_110 = inverse(T_camera_105) * T_camera_110`. Neither the camera's world
pose nor the wall-mounted UR base frame is used as the reference. Both markers
must be observable through a time-consistent dynamic TF chain. The lookup uses
one common timestamp, not independent latest observations from each marker.

Only distinct timestamps newer than capture start count. Stale, malformed,
out-of-order and repeated transforms do not create extra evidence. A small
timestamp lead up to 30 ms is tolerated for this metadata only. Captures retain
all accepted transforms, their translation mean and sign-aligned quaternion
mean, per-axis translation sample standard deviation and angular RMS spread.
The mean assumes a stationary burst with modest angular noise; inspect the
raw samples/spread for marker-pose ambiguity. Multiple frames reduce random
noise, not calibration bias. A single sample has `spread_available=false`.

One `AwpConfiguration` result is published on
`/cut_pose_experiment/configuration` (generic: `/awp_excitation_server/configuration`),
with the campaign ID, requested/accepted counts and quality flags. The topic is
reliable/transient-local for late readers and is included in the recorder script.
The existing exporter writes these messages, including raw transforms, to
`configuration.jsonl` alongside the IMU/tilt/event CSVs.
At campaign start a `valid=false` pending/disabled message replaces the preceding
campaign's latched result. Preview-only campaigns do not acquire marker data.

Missing transforms produce `valid=false`; a partial burst retains the available
data with `valid=true, complete=false`. Neither condition aborts the experiment.
They describe uncertainty for subsequent analysis. Normal operator stops,
motion supervision and IMU watchdogs still apply. The snapshot neither modifies
the planned robot trajectories nor grants authorization.

## Tool-mounted K4A IMU

Both campaign nodes now subscribe to `/k4a/imu` using best-effort SensorDataQoS.
The K4A is a third, independent settling channel; it is **not** fused into the
robot-base tilt estimator or into the production supervision pipeline.

The default configuration accepts the expected 40â€“50 Hz input. These parameters
are startup-only/read-only; edit the experiment YAML before restarting:

```yaml
k4a_enabled: true
k4a_imu_topic: /k4a/imu
k4a_required_for_settling: true
k4a_max_sample_age_s: 0.50
k4a_max_future_stamp_s: 0.030
k4a_settle_window_s: 1.0
k4a_min_rate_hz: 30.0
k4a_settle_accel_rms_m_s2: 0.20
k4a_settle_gyro_rms_rad_s: 0.025
```

- `k4a_required_for_settling: true`: K4A freshness is required for motion admission
  before each move; during an approved move, the dropout grace below applies.
  Its own settling criterion must pass before advancing.
- `false`: subscribe and publish metrics, but camera loss/rate/vibration does not
  stop or hold the campaign. The two base IMUs remain required.
- `k4a_enabled: false`: do not create the K4A subscription or gate on it.
- The 30 Hz value is a **minimum measured rate**, not a command to the camera
  driver. There is no requirement to receive exactly 50 messages per second.
- A low measured rate makes settling incomplete and can reach the existing
  bounded settling timeout; it does not immediately stop an otherwise fresh
  stream during motion. Required data loss beyond `imu_dropout_grace_s` requests
  a stop; a brief dropout is recorded as uncertainty and settling waits.
- `k4a_max_future_stamp_s` tolerates a bounded lead of the camera's device-derived
  timestamp over the receiver clock. The default is 30 ms (startup-only, allowed
  range 0â€“100 ms). A tolerated future stamp is assigned the callback receive time
  for freshness/window calculations; it is not placed in the future. Source stamps
  must still increase, and stale/malformed samples are still rejected. This is
  separate from the 500 ms stale-data limit. Base MPU inputs retain their 5 ms
  future-stamp tolerance; production supervision is unchanged.
- RMS thresholds are experiment defaults to assess against measured stationary
  noise, not calibrated thresholds for the camera. They can differ from the MPU
  thresholds without changing production supervision or its watchdogs.

Settling uses real sample timestamps and a window ending at the latest accepted
sample. At least ten samples and 90% temporal coverage are required, plus the
configured minimum rate. Duplicate/out-of-order stamps are rejected. Gaps longer
than that channel's freshness limit inside the window also prevent settling.
Residual RMS is computed about each channel's mean, so gravity and constant bias
are not mistaken for vibration. The existing observation and continuous settling
hold durations still apply to all required channels together.

To use your edited YAML with the launch file:

```bash
ros2 launch hb_robot_awp experiment.launch.py mode:=cut \
  params_file:=/home/zk-pac/cut_pose_experiment.yaml execute_motion:=false
```

Each node publishes one metric message per enabled IMU at 1 Hz on
`/cut_pose_experiment/imu_settling` or `/awp_excitation_server/imu_settling`.
`hb_robot_awp/msg/ImuSettling` includes measured rate, source age, coverage,
maximum gap, acceleration/gyro residual RMS, limits, rejection count and the
reason a channel has not settled. Values remain in each sensor's own frame;
the scalar vector RMS is invariant to a fixed mounting rotation.

On a settling timeout, `SETTLING_GATE` events report each required sensor's reason,
measured rate, window coverage, RMS values/limits and cumulative rejected counts
split into future-stamp, stale-stamp, out-of-order and malformed samples. These
events appear in the existing `~/events` topic and `/rosout`; no new message or
topic is required. `SETTLING_TIMEOUT` also reports the attained continuous quiet
hold and the required duration. Inspect these before relaxing settling limits.

The recorder now includes `/k4a/imu` and both metrics topics. If you change the
camera topic, pass the matching recorder environment variable:

```bash
K4A_IMU_TOPIC=/my_camera/imu ros2 run hb_robot_awp record_awp_excitation.sh /path/to/trial
```

The CSV exporter additionally writes `imu_settling.csv`. The raw K4A measurements
remain in the bag for spectral/transient analysis. Its arm-tip location makes it
useful for measuring settling of the complete baseâ€“armâ€“tool assembly. It cannot
by itself distinguish platform deflection from joint motion or arm/tool flexure;
compare it with both base IMUs and `/joint_states`, especially after motion ends.

## Passive attitude measurement

Run the estimator before the campaign, with the robot stationary for bias
calibration. The two inputs are `/mpu6050/imu` and `/mpu6050_2/imu`.

```bash
ros2 run hb_robot_awp attitude_node.py
ros2 topic echo /awp_attitude/imu_1 --once
ros2 topic echo /awp_attitude/imu_2 --once
# At a settled inspection_home, with both estimates valid:
ros2 service call /awp_attitude/zero std_srvs/srv/Trigger '{}'
ros2 run hb_robot_awp record_awp_excitation.sh /path/on/local/ssd/awp_trial
```

Both base MPU6050 mounting rotations are now configured as **+90Â° about physical platform
Z**, as confirmed: sensor +X maps to platform +Y and sensor +Y maps to platform âˆ’X.
The `base_from_sensor_xyzw` quaternion is `[0, 0, 0.70710678, 0.70710678]` for both.
Acceleration and angular velocity are rotated before filtering/bias calibration.

`platform_frame: HB_carriage` makes the physical reference explicit. The legacy
parameter spelling `base_from_sensor` means **this physical platform**, not
`ur10e_base` or `ur10e_base_link`. No UR base rotation is applied by the attitude
node, and it does not perform TF lookups. Changing platform_frame alone changes
only the frame label: if the chosen frame's axes differ, the mounting quaternions
must also change.

The repository's fixed chain is:

```
world --identity--> HB_carriage --Rz(180Â°)--> robot_mount
      --Rx(90Â°)--> ur10e_base_link --Rz(180Â°)--> ur10e_base
```

Thus world and HB_carriage are nominally aligned in the current URDF, while the
UR arm/controller base axes differ substantially. The SRDF uses ur10e_base_link
as the manipulator chain root; the experiment sends named joint-space targets
through MoveIt and retains those fixed mount transforms. Its startup log reports
MoveIt's planning frame. Do not change the arm chain root to compensate IMU axes.
The attitude message identifies the measured platform frame; its orientation is
platform-to-gravity-level with arbitrary yaw, not an authoritative TF.

These are the node defaults and are also explicit in `config/attitude.yaml`.
An older custom parameter file with identity quaternions will override these new
defaults; update it before use. Mount parameters are read-only after startup.

The reported translation offsets (at most about 5 cm) do not alter a stationary
gravity-based attitude estimate. No exact offsets were supplied, so no translation
or lever-arm acceleration compensation is invented. During rotation, compare raw
accelerations with that lever-arm effect in mind. The K4A does not inherit this
base-sensor mounting transform. No mounting calibration is inferred from gravity
alone, and no authoritative TF is broadcast by this experiment.

`rpy_rad` is gravity-referenced roll/pitch and gyro-relative yaw.
`delta_rpy_rad` is the relative quaternion rotation since zero/calibration,
expressed as roll/pitch/yaw. Two 6-axis IMUs do not provide absolute yaw or base
translation. Quaternion filtering avoids directly averaging Euler angles.

The filter estimates a stationary gyro bias, integrates gyro at the input header
interval, and uses gravity feedback when acceleration magnitude is plausible.
Acceleration rejection is only a heuristic; low-frequency translational
acceleration can still bias apparent tilt. Compare settled measurements and both
channels. `max_sample_gap_s` (default 0.30 s, startup-only) controls the largest
accepted integration interval. A longer gap invalidates the estimate and requires
stationary recalibration, but preserves the operator's zero reference and the
previous yaw gauge. `calibration_generation` changes and `status` reports yaw
uncertainty until an explicit zero. Analyze such intervals as discontinuities;
preserving a baseline does not reconstruct motion during missing samples.
`max_sample_age_s` remains 0.30 s: missing input is never restamped as fresh.
Zero is retained through gaps/recalibration within a node run, not a node restart.

The current bridge stamps at ROS publication, so these intervals include bridge
scheduling jitter. This is adequate for an initial **settled pose comparison**,
not a claim of accurate high-frequency system identification. Preserve device
sample times in a future bridge interface before fitting dynamic platform models.
The estimator never changes the existing supervision thresholds or fills missing
raw measurements into the safety stream.

## Centre-view kerf acquisition

InspectProfile and its registration pipeline are unchanged. InspectCut now uses
one middle station per requested feature by default. The existing calibrated
optical frame, bounded IK alternatives, transit planner, full-route preview,
approval, and mandatory return-home planning still apply.

| InspectCut parameter | Default | Meaning |
|---|---:|---|
| `center_view_only` | true | One centre station per selected feature; false restores sweep stations |
| `min_capture_frames` | 8 | Minimum distinct fresh RGB-D frames at each station |
| `max_capture_frames` | 20 | Stop adding frames at this limit |
| `min_feature_points` | 2000 | Valid feature-scoped projected returns accumulated over frames |
| `station_capture_timeout_s` | 20 | Bounded capture window; an in-progress receiver wait can add up to acquisition_timeout |
| `depth_profile_pixel_stride` | 2 | Pixel stride inside the projected feature ribbon |
| `kerf_half_band` | 0.015 m | Broad diagnostic point ribbon about the cutting plane |
| `kerf_half_width` | 0.001 m | Strict slit corridor for geometric ray classification |
| `task_state_timeout_ms` | 500 | Unchanged freshness watchdog |

An explicit action samples_per_viewpoint is a minimum, combined with
min_capture_frames; max_capture_frames is raised to that explicit minimum if
necessary. The independent BT uses zero to leave sampling/standoff settings to
the server. Parameter changes require restarting the server; these parameters
are read at construction. The supplied skills launch explicitly sets the main
defaults, so change those launch values when experimenting.

Repeated points count as repeated observations, not independent spatial coverage.
The density threshold controls acquisition volume, not separation verification.
Insufficient density is reported with the acquired frame/return counts. A single
view can leave occluded intervals UNKNOWN. It is not guaranteed to see the whole
feature merely because the middle is visible.

## Feature-normal depth plot

```bash
ros2 run hb_robot_skills plot_kerf_depth.py --feature right_web --frames 20
```

For playback, publish only the diagnostic topic:

```bash
ros2 bag play /path/to/bag --topics /inspect_cut_server/depth_profile
```

This reads `/inspect_cut_server/depth_profile` (`KerfDepthProfile`). It works live
or during bag playback and sends no motion commands. It retains bounded history,
resetting whenever cut/feature/geometry/pose/execution identity changes.

For trimmed feature endpoints a,b, tangent t=(b-a)/length and inward unit normal n:

```
s = dot(model_front_intersection - a, t) / length
depth = dot(measured_point - a, n)
```

The abscissa is the ray's front-surface position, so a background return beyond
the web retains the web interval it traversed. Depth is not camera range.
Web endpoints use the planner/evaluator's existing 12.5 mm trim at each flange
junction. This avoids assigning flange regions to web evidence. Only rays whose
first modeled hit lies on the selected feature are retained. Flanges remain in
the geometry as occluders, but their returns cannot become web evidence.

The upper plot shows raw measured depths, modeled front/back depth and per-ray
UNKNOWN/OPEN/MATERIAL. Invalid depth stays NaN/UNKNOWN; no returns cannot prove a
hole. Rays outside the strict slit corridor remain diagnostic UNKNOWN even when
included in the wider point ribbon. Grazing rays are rejected. The lower plot
shows the **existing fused-bin evaluator**, not a vote over all displayed points.
Dense diagnostic points do not silently change recut decisions.

The existing evaluator samples three projected rays per bin. MATERIAL is sticky;
all three sampled OPEN rays can mark a bin open. `allow_sampled_open_verdict=false`
still prevents that sparse test from declaring through-thickness separation.
Depth uncertainty remains a configured geometric bound, not a calibrated
probability. A roughly 1 cm registration offset is larger than the default 2 mm
uncertainty: the plot exposes it, but collecting more frames does not remove it.
Do not interpret a systematically displaced surface as reliable repair evidence.

## Scheduling and rosbag

The producer's IMU callbacks and 50 ms supervision timer now have separate owned
executors. InspectCut's TaskState/platform callbacks and watchdog have an owned
executor. MoveIt STOP runs on another worker; cloud/action serialization no
longer holds the TaskState mutex. Completed acquisition is finalized before
large result transport, while admission stays occupied until delivery. Real
faults during planning/motion/acquisition still latch. Downstream operations
still require live matching TaskState.

Append these to your existing recording command; keep the point clouds:

```bash
ros2 bag record -s mcap \
 /task_state /platform_supervision /task_session/status /rosout \
 /task_state_server/timing /inspect_cut_server/timing \
 /inspect_cut_server/depth_profile /inspect_cut_server/ray_samples \
 /inspect_cut_server/kerf_cloud /inspect_cut_server/observations
```

`/observations` includes full RGB/depth/calibration/poses and can be large; it is
needed for offline re-evaluation. The dense depth topic alone supports plotting.
Record timing topics from both ends in the same run. Timing publishes at 1 Hz,
with latest values and maxima since node start; it adds no per-point logging.

| Field | Interpretation |
|---|---|
| producer `timer_lateness_ms` | Excess of actual timer start-to-start interval over 50 ms (not absolute ROS timer deadline error) |
| producer `callback_duration_ms` | Complete supervision update duration |
| producer `publish_duration_ms` | Time spent publishing TaskState + platform supervision |
| `state_lock_wait_ms` | Waiting for the corresponding state mutex |
| receiver `source_age_at_entry_ms` | Message header age at callback entry; transport + publisher timing + executor delay + clock offset |
| receiver `callback_gap_ms` | Gap between accepted TaskState callback entries |
| receiver `middleware_arrivals` | Cumulative middleware arrival notifications; does not pair individual arrivals to callbacks |
| receiver `callback_duration_ms` | Callback processing, locking and guard evaluation |

An ordinary bag cannot reconstruct executor queue time or timer scheduling from
message header/record timestamps alone. `/rosout` contains selected log messages,
not these full measurements. These diagnostics localize delays but **do not claim
to measure isolated DDS wire latency**. Exact publish-to-take/callback timing needs
ROS tracing/LTTng and synchronized clocks where hosts differ. Diagnose publication
gaps first, then source age/receiver gaps/lock waits; do not simply raise the
watchdog to hide load. Dedicated executors cannot guarantee deadlines under CPU,
memory, or DDS backpressure saturation.

Export measurements and timing directly from a bag, without publishing anything:

```bash
ros2 run hb_robot_awp export_experiment_csv.py /path/to/bag --output trial_csv
```

This writes `tilt.csv`, `timing.csv`, `imu_settling.csv`, and `events.csv` when those topics exist.
Use the SETTLED/MEASUREMENT_COMPLETE event times to select the stationary windows
at each posture. Compare both channels' roll/pitch and the intervening home
baselines; check calibration_generation, validity, and sample ages before fitting
any pose-dependent correction. The CSV retains both sample and bag timestamps.

## Experiment dropout tolerance

The attitude node accepts `max_sample_gap_s: 0.30` in `config/attitude.yaml` or:

```bash
ros2 run hb_robot_awp attitude_node.py --ros-args -p max_sample_gap_s:=0.30
```

Both experiment executables accept `imu_dropout_grace_s: 1.0` (startup-only).
This is additional time after each channel's freshness limit: with the defaults,
base data become stale at 0.30 s and exceed grace at 1.30 s; required K4A data
become stale at 0.50 s and exceed grace at 1.50 s. Set grace to zero for the prior
strict experiment behavior. A channel with no initial sample has no grace.

Brief stale intervals do not abort an already approved movement or the campaign.
They publish IMU_DROPOUT/IMU_RESTORED events on the existing `~/events` topic.
Before another move, the worker waits for fresh IMUs and rechecks the robot state.
Settling never accepts stale data: the stable hold resets and, after recovery,
the deadline allows a fresh quiet window plus the hold interval. The existing
`~/imu_settling` metrics continue reporting freshness/rate/coverage honestly.

Record `~/events`, `~/imu_settling`, `/awp_attitude/imu_1`, `/awp_attitude/imu_2`
and the raw IMU topics to mark uncertain intervals during analysis. They are
already in `record_awp_excitation.sh`; no new diagnostics subsystem is needed.
Persistent IMU loss beyond grace, stale joints during execution, operator stop,
and motion/process faults still stop the experiment. Production supervision is unchanged.

Restart only the experiment/attitude nodes when ready to use these startup
parameters. Restarting the attitude node requires establishing zero once again;
automatic in-process recalibration no longer replaces it.

## Joint feedback during approval and idle waits

The 500 ms joint-feedback watchdog applies while a MoveIt execution is active.
Idle planning, observation and approval waits retain the campaign during a joint
feedback lapse. They wait for fresh joint feedback before continuing.

`APPROVAL_FEEDBACK_WAIT` means the previewed plan remains pending. An approval
request received without fresh joints returns `accepted=false` without treating
it as operator rejection. Approve when `JOINT_FEEDBACK_RESTORED` is reported.
After campaign approval, an idle feedback lapse holds the next leg until feedback
returns and the robot state/start position can be revalidated. The existing
campaign approval remains effective; there is no additional approval prompt.
The sequence then continues automatically. Use `~/stop` to cancel that approval
and end the campaign if automatic continuation is no longer wanted.

An execution-time lapse still stops at the unchanged 500 ms limit and reports
its measured callback age. Operator stop, motion/process faults and the IMU
outage policy remain effective. A stopped execution is not automatically resumed.
Recording-related delivery delays still require separate timing measurements.
