# Optional LiDAR environment before InspectProfile

## Minimal profile experiment

`hb_robot_bringup/launch/inspect_profile.launch.py` starts only
`inspect_profile_server`, `task_state_server` and `capture_cut_environment_node`.
It starts no BT, cutting/kerf/recovery servers, sensors, MoveGroup or recording.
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

InspectProfile performs the stationary environment capture itself before RGB-D
acquisition, runs its usual bounded NBV routine, returns to `inspection_home`,
and commits the best usable profile through TaskState. The robot and camera
masks remain enabled; the pre-profile capture does not exclude the workpiece.

The experiment reads all three nodes' parameters from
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

The catalog contains 28 examples: IPN, IPE, HEA and HEB at nominal sizes 120,
140, 160, 180, 200, 240 and 300. HEA/HEB are the H-section families; HEA's actual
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

## Full skills workflow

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
