# Optional LiDAR environment before InspectProfile

## Minimal profile experiment

`hb_robot_bringup/launch/inspect_profile.launch.py` starts only
`inspect_profile_server`, `task_state_server`, `capture_cut_environment_node`
and `return_to_inspection_home_server`.
It starts no BT, cutting/kerf/cut-recovery servers, sensors, MoveGroup or recording.
It waits for an explicit `/inspect_profile` goal; launching it alone does not
capture or move the robot.

Keep normal robot/MoveGroup bringup, robot_state_publisher, joint states, Kinect
`/k4a/rgbd`, LiDAR and both configured platform IMUs running. TaskState provides
`/platform_supervision` and `/task_state/commit_workpiece`; no torch server is
needed for an initial profile commit. Start this instead of `skills.launch.py`.
If TaskState is already running independently, use `start_task_state:=false`.

After building/installing the affected perception, skills and bringup targets:

```bash
source install/setup.bash
ros2 launch hb_robot_bringup inspect_profile.launch.py
```

This experiment launch enables environment capture by default, with 20 mm
voxels/collision cubes. The ordinary skills launch and profile YAML retain their
existing default of capture disabled. Use `get_env_collision_objects:=false`
to omit capture and its node, or `inspection_environment_voxel_size_m:=0.015`
to use 15 mm cubes. `scene_base_frame` sets the same frame on both servers.

Start a run from another terminal:

```bash
ros2 action send_goal /inspect_profile hb_robot_interfaces/action/InspectProfile \
  '{max_views: 3, samples_per_view: 3, depth_range: 0.75, camera_standoff: 0.4}' --feedback
```

Review each planned motion and approve it through the existing RViz panel or:

```bash
ros2 service call /approve_profile_motion hb_robot_interfaces/srv/ApproveMotion '{approve: true}'
```

When InspectProfile is idle, request a standalone return using the existing
action server:

```bash
ros2 action send_goal /return_to_inspection_home \
  hb_robot_interfaces/action/ReturnToInspectionHome '{}' --feedback
```

This action plans, checks and executes a path to the SRDF `inspection_home`
state. It uses the same MoveIt configuration and experiment clock; launching
the server does not issue a return goal. The standalone action executes its
validated plan directly, without the profile inspection approval service.

InspectProfile performs the stationary environment capture itself before RGB-D
acquisition, runs its usual bounded NBV routine, returns to `inspection_home`,
and commits the best usable profile through TaskState. The robot and camera
masks remain enabled; the pre-profile capture does not exclude the workpiece.

The experiment reads the profile, TaskState and capture parameters from
`hb_robot_bringup/config/experiment.yaml`. Edit the **source** file and rebuild
`hb_robot_bringup` (or pass its absolute path with `experiment_config:=...`).
No separate `profile_experiment.yaml` or hidden profile YAML overrides are used.
Top-level `experiment` settings control TaskState startup, shared frame and clock;
the three named `ros__parameters` scopes configure their respective nodes.
Optional CLI arguments override only the named setting; otherwise YAML wins.
The existing experimental supervision limits, registration, NBV/home/joint bounds,
fit targets and motion approval remain unchanged. Motion approval is always enabled.

For automatic family identification, edit this scope:

```yaml
inspect_profile_server:
  ros__parameters:
    expected_profile: ""
    profile_families: [IPN, IPE, HEA, HEB]
    profile_names: []
```

`profile_names: []` means all catalog sizes within the selected families. Set, for
example, `[IPN_160, IPE_160, HEA_200]` to restrict sizes; names must belong to the
selected families. `expected_profile: "IPN_160"` pins a known size and must also
pass those allowlists. Invalid names, unknown families and an empty family list
fail explicitly. Parameters are read at startup: restart the experiment after
changing them. `[PROFILE LIBRARY]` logs the exact active candidates once.

The catalog contains 29 examples: IPN, IPE, HEA and HEB at nominal sizes 120,
140, 160, 180, 200, 240 and 300, plus IPE_600 (600 mm depth, 220 mm flange width,
12 mm web and 19 mm parallel flanges). IPE_600 uses the same line-only geometry
and is included when IPE is enabled and `profile_names` is empty. A measured
210 mm width is not an exact match to this nominal 220 mm section; confirm the
dimensions before treating the profile identity as known.
HEA/HEB are the H-section families; HEA's actual
height differs from its nominal name (HEA_200 is 190 mm high). Dimensions are from
[ArcelorMittal's section tables](https://sections.arcelormittal.com/repository2/Sections/Sections_MB_ArcelorMittal_FR_EN_DE_V2026-1.pdf).
The existing 12-line 2D primitive representation is reused, including the legacy
IPN 14% taper and flange-thickness convention; root/toe fillets are not modeled.
These are nominal fitting approximations. No change is made to IPN_160 geometry.
IPE/HEA/HEB use parallel flange faces. This is a bounded example catalog, not every
standard size. Restrict families/sizes to reduce matching computation for a campaign.
The legacy non-experiment shortlist remains IPN_120/IPN_160/IPN_200, and full skills
continues to load its existing known-IPN_160 profile configuration.

Acquisition budgets (`max_views`, `samples_per_view`, `depth_range`,
`camera_standoff`) remain action-goal fields as shown above; this launch does not
send an action automatically. Larger columns may require a different standoff or
view budget; the existing home and joint travel bounds still apply.

For a column viewed from about one metre, use a corresponding goal rather than
the small-beam 0.4 m standoff / 0.75 m depth range, for example:

```bash
ros2 action send_goal /inspect_profile hb_robot_interfaces/action/InspectProfile \
  '{max_views: 3, samples_per_view: 3, depth_range: 1.5, camera_standoff: 1.0}' --feedback
```

The experiment enables `nbv.sample_home_distance`: in addition to the requested
standoff ring, candidates orbit at the inspection-home camera's measured radius
and axial height. This avoids forcing a distant column view onto a close ring or
changing its height before IK. The experiment camera bound is 0.45 m from home
and position tolerance is 0.05 m; orbit, minimum view separation, joint travel,
collision checks and motion approval are retained. The normal skills default
for the additional ring is false. `[NBV SAMPLING]`, `[NBV IK]` and `[NBV SEARCH]`
separate envelope/diversity, pose sampling, IK, collision, joint bounds and gain
rejections. A failed IK search is not proof that the view is unreachable.

Experiment LiDAR capture retains its four-second window, three-metre range and
20 mm collision cubes, but requires eight scans spanning at least 1.5 seconds
and two independent scan votes per voxel. `estimated_hz: 11.0` and
`scan_lenience: 36` set the count requirement (`max(5, min_voxel_scans,
floor(duration*estimated_hz)-scan_lenience)`). `scan_span_lenience_s: 2.5` sets
the independent span requirement (`max(0.33, duration-scan_span_lenience_s)`).
Its normal default remains 0.20 seconds. `[ENV COVERAGE]` reports both actual
and required values. These allowances do not change state/TF freshness or
platform stability checks; fewer votes can miss intermittently observed objects.

## Profile fitting cost and candidate history

The `profile_fit` scope in `experiment.yaml` (and in the normal skills profile
configuration) provides these startup parameters:

```yaml
profile_fit:
  coarse_points_per_section: 48
  refine_top_n: 5
  candidate_retention_fraction: 1.0
  candidate_retention_minimum: 2
```

Every active profile is fitted on a spatial sample of each section, preserving
paired surface normals and equal section weights. Every resulting pose is then
scored on the same full section cloud. The top five coarse candidates receive
full-cloud refinement; any additional candidate entering the leading pair after
full scoring is refined too. `refine_top_n: 0` refines all candidates.
`coarse_points_per_section: 0` restores exhaustive full-section fitting. The
full section retains its existing voxel sampling and point cap. There is no
squared-error budget pruning or change to fit acceptance thresholds.

Only the fitting translation units compile with `-O2 -g`; debug symbols,
assertions and the existing floating-point options are retained. Disable this
with CMake `-DHB_OPTIMIZE_PROFILE_FIT=OFF` for a comparison build.

`candidate_retention_fraction: 1.0` disables elimination between views. For
example, `0.5` retains the best half after each successful view, down to
`candidate_retention_minimum` (at least two unless a single known profile was
explicitly selected). The full configured library is restored at each new
inspection goal. Retention is a heuristic: a partial first view can eliminate
the correct profile. Logs and messages identify searches over a retained subset.

`/profile_inspection/candidate_evaluations` publishes one
`hb_robot_interfaces/msg/ProfileCandidateEvaluations` message per successful
view fit, with the goal ID, view index, point counts, times and an entry for every
configured profile. Plot `coarse_score` and `full_score` separately by profile
name and view. `full_rms_m`, `full_inlier_fraction`, `full_fit_cost_m`, ranks and
`refined` explain the ranking. All active full scores use the same full data,
but only entries with `refined=true` received full-cloud optimisation. The
support score is `max(0, 1 - rms_m / 0.02) * inlier_fraction`, not a calibrated
probability. Ranking uses fit cost, which also includes the existing normal and
visibility terms. Eliminated candidates have `evaluated=false`, NaN current
scores and `last_evaluated_view`; old scores are never presented as new evidence.
The topic is best-effort/transient-local with ten samples of history.

## Profile-aware clustering

The isolated experiment exposes:

```yaml
profile_clustering:
  enabled: true
  connection_scale: 0.5
```

The original 40 mm connected components and nearest-component ranking are
retained. Each active profile proposes a connection radius of
`max(0.04, connection_scale * hypot(height, width))` metres: approximately
88 mm for IPN_160 and 320 mm for IPE_600 at the default scale. Setting
`enabled: false` restores the original selection. This is a gap threshold,
not an extension of the fitted extrusion or a change to profile dimensions.

Nearby component pairs and unions are anchored to the original component;
connections cannot chain indefinitely through fixtures. Duplicate unions are
tested once. Coarse fitting uses profiles whose radius can span the proposed
gap. Promising unions receive the existing full-section candidate search.
The first full-valid finalist in coarse-score order wins; this is a selection
heuristic, not a guarantee of globally optimal segmentation.

The original and proposed fits are scored against the same bounded sample of
the candidate 3D clouds, with point-count weights, profile visibility, surface
normals and an axial-normal penalty for end faces. A union must improve this
common-data cost, either explain each added component at the existing
`inlier_fraction_target` or improve both its inlier support and fitting cost
over the original, and keep the original component's RMS within the
larger of its baseline RMS and `rms_target`. These decide cluster selection;
failure retains the original best-available result and does not fail acquisition.
An incomplete but improved added surface is not rejected merely for falling
short of the final inspection target. The usual final fit targets still apply.
Clouds remain measured points: no synthetic bridge points are inserted.

`[PROFILE CLUSTER]` reports each proposal, connecting gap, candidate profile,
original/proposed cost, per-component support and the exact selection reason.
`/profile_inspection/clustering/comparison` retains that report with view and
timestamp. `/profile_inspection/clustering/original` and
`/profile_inspection/clustering/selected` show bounded diagnostic clouds in the
scene frame when `registration.publish_debug_clouds` is enabled. All three use
best-effort/transient-local QoS. Candidate scores and poses continue to describe
the selected cloud; the full active library participates in its final search.

## Full skills workflow

### Scene-update retries during inspection

InspectProfile sends its temporary `inspection_workpiece` object through a
dedicated ROS context/executor, separate from its diagnostic cloud publishers.
`scene_update_attempts` defaults to **3** and `scene_update_reply_timeout_s` to
**3.0**. These are stationary RPC budgets, not motion-watchdog settings.
After a missing or rejected ApplyPlanningScene reply, it reads MoveIt's scene
within the same per-RPC budget and compares the complete sphere geometry and
positions. A matching object confirms the update even if its original reply
was lost. Otherwise the exact same ADD replacement is retried; no observation
is reacquired or refitted. Three attempts allow at most six RPC waits.
Successful confirmation is copied into the local planning scene before NBV.

Fit metrics and diagnostic poses are published before this transaction.
`[PROFILE POSTFIT]` brackets diagnostic publication; `[PROFILE SCENE]` and
`[PROFILE SCENE RPC]` identify dispatch, reply, verification, retry and local
synchronization. QoS, collision geometry, fit targets and motion watchdogs
are unchanged. If every attempt fails, the action returns the best available
pose and fit metrics with `success=false`, `PLANNING_FAILED`, and an explicit
`best_available_uncommitted` selection report. It remains stationary and does
not claim a committed workpiece. This preserves experimental measurements
without allowing downstream motion against an unconfirmed scene.

Enable on the skills launch (no BT change is needed):

```bash
ros2 launch hb_robot_bringup skills.launch.py get_env_collision_objects:=true
```

`inspect_profile_server.get_env_collision_objects` defaults to `false` in
`config/profile_inspection.yaml`. The launch argument overrides that default.
When enabled, InspectProfile first waits for stable supervision, calls
`/capture_profile_environment`, and synchronizes its planning scene before the
first RGB-D observation and normal NBV loop. Capture failure returns an explicit
acquisition failure without starting inspection motion.

The endpoint is provided by the existing C++ `capture_cut_environment_node` and
uses the existing `CaptureCutEnvironment` service type. For this endpoint only,
request revision fields are replaced with a snapshot of current TaskState;
an accepted scene/workpiece is not required. Freshness, revision consistency,
fault, platform stability, timestamped TF, range, robot/camera masks, scan votes
and capture limits are retained. No workpiece/extrusion mask is applied, even
if an old workpiece object exists. LiDAR points are collision geometry only;
they do not enter RGB-D registration or profile fitting.

`inspection_environment_voxel_size_m:=0.02` configures a 20 mm voxel grid and
full-size collision cubes, compared with the existing 50 mm cut capture grid.
It does not shrink cubes inside a coarse grid. Adjacent Z cells are coalesced
into boxes by the existing code. Capture duration/range/scan voting and robot
padding are shared with normal environment capture.

Objects are named `profile_environment_*`, so they are not advertised as the
accepted cut environment. They remain in MoveIt through the inspection and
are replaced by the next environment capture (profile or cut), or removed by
`/clear_cut_environment`. The later normal cut capture still requires and
filters the accepted workpiece. Existing workpiece collision objects are never
deleted by either capture. Turning the option off skips new capture; it does
not erase collision geometry already in MoveIt.

Diagnostics: `[ENV CAPTURE] mode=pre_profile ... workpiece_mask=0`, then
`[PROFILE ENV] Applied and synchronized ...`. Existing
`/cut_environment/debug_robot_masks` also displays the smaller occupied voxels.
For a non-`world` scene, set the capture node's `inspection_environment_frame`
to InspectProfile's `scene_base_frame`.
