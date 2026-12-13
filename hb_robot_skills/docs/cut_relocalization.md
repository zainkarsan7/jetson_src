# Optional feature-local cut relocalization

`relocalize_cut` defaults to **false**. Enable it on both skills and BT launches.
Only independent feature planning supports this option. The normal profile
inspection, global workpiece commit and environment capture stay in place.

## Build and start

The interfaces changed (`CutLocalContext`, `RelocalizeCut`, and the inspection
goal/evidence). Rebuild and source the interfaces and all consumers together;
do not mix old installed message definitions with the new executables.

On the Jetson (where the attitude package is named `hb_robot_awp`):

```bash
colcon build --packages-select hb_robot_interfaces hb_robot_perception hb_robot_skills hb_robot_task_planner hb_robot_bringup hb_robot_awp
source install/setup.bash
ros2 launch hb_robot_bringup skills.launch.py relocalize_cut:=true relocalization_correction_mode:=1
# Separate terminal, same sourced overlay:
ros2 launch hb_robot_bringup hb_robot_bt.launch.xml relocalize_cut:=true
```

Use `independent_recovery.xml`, the normal default. The interrupted-feature
recovery subtree and `baseline_ind_plan.xml` also include the optional step.
Other/custom trees must call `RelocalizeCut` before executing an enabled feature;
the cut server rejects an unlocalized enabled plan even if a tree omits the node.
The standalone recovery debugger does not drive this new action automatically.

Usual live dependencies remain: MoveGroup and robot controllers, TF, RGB-D
camera, TaskState/platform supervision, and the existing height/torch bridges.
Relocalization uses the existing `/k4a/rgbd` acquisition implementation.

## One feature cycle

1. Global planning retains the normal feature trajectory and plans a center
   camera station using InspectCut's optical-pose generator and the cut
   approach/retract IK seeds. It checks the station's home and cut connections.
   Those connections reuse the existing transit portfolio (including guided PTP),
   with requests directed to the private scene and a bounded per-edge budget.
2. `RelocalizeCut` previews home-to-station and waits for **Approve Cut Motion**
   (`/approve_cut_motion`). The torch remains off and height must be home.
3. At the station, wait for platform settling, capture several fresh RGB-D
   frames, estimate a bounded correction, and adapt the selected feature in a
   detached planning scene. This is a distinct stored plan, not a mutated global
   plan. The initial joint solutions seed the corrected process endpoints.
4. `ExecuteCut` previews and requests approval for the adjusted station-to-cut
   and cut-to-station trajectory. The return is corrected retract -> original
   retract -> saved station: only the short PTP connector is new, and the original
   retract-to-station trajectory is retained. Its existing torch sequence, freshness checks,
   collision checks and physical execution ledger still apply.
5. `InspectKerf` uses the **exact saved station joints**, calibrated optical pose
   and corrected feature estimate. It captures there, then returns home using
   the saved station-to-home trajectory. Its normal inspection approval remains.
6. Validation is scoped to this feature, physical execution epoch and local
   context ID. Residual material can produce a new recut, with another local
   measurement and approvals. Other features retain their original global plans.

The global planning preview includes all seven legs. After measurement, the
adjusted cut preview includes the stored home leg for context; the cut approval
authorizes the cut-through-return-to-station portion. Inspection separately
approves its acquisition/home route. No approval authorizes a future adaptation.

## Pose estimate and attitude prior

Configuration is installed at `share/hb_robot_skills/config/cut_relocalization.yaml`.
`relocalization.correction_mode` replaces `depth_only`: **0** keeps only the
selected surface-normal displacement, **1** fits observable XYZ translation
with rotation fixed, and **2** fits the full pose. The YAML now defaults to 1;
the launch argument `relocalization_correction_mode` overrides the YAML for one
run. Without either setting the executable also defaults to mode 1. Modes 0 and 1
disable the attitude rotation prior, including its required-attitude gate.
Mode 1 solves a three-variable system directly and preserves orientation
exactly. Its minimum observable rank is 1/3; unsupported tangential directions
retain zero correction. Mode 2 retains the existing minimum rank of 3/6.
Mode and XYZ/rotation corrections are printed with every accepted fit.

The launch YAML uses a first-trial envelope of 50 mm feature-frame-origin
displacement, 0.12 rad rotation (6.88 degrees), and 30 mm correspondence distance.
The executable fallbacks when this YAML is not loaded remain 30 mm, 0.08 rad and
20 mm respectively. These parameters are read at node initialization; changing
the YAML or setting a parameter on an already running node does not reload the
active relocalizer. Recover home using the current session before restarting the
skills launch, since a restart discards stored plans and recovery context.

The fit still requires 4 mm point-to-plane RMS, at least 50% correspondence
coverage, and eight preferred fresh captures. If the capture deadline expires,
at least three fresh frames
are required (`relocalization.min_capture_frames`); both feature clouds must still
contain at least 100 distinct 2 mm voxels, and all ICP quality gates still apply.
The wider transform envelope does not relax the joint-branch, collision,
supervision or adjusted-trajectory approval checks. It is trial tuning, not a
validated error envelope. A correction-bounds rejection happens during ICP;
its printed RMS/overlap describe the correspondences before that iteration's
update. A fit allowed to continue must still pass the final quality evaluation.

The attitude node now also publishes standard `QuaternionStamped` messages at
`/awp_attitude/imu_1/orientation` and `/awp_attitude/imu_2/orientation`, only while
its filter is calibrated, valid and fresh. Start it **before global profile
inspection** and keep it running. Rebuild the local `awp_excitation` package
(or apply the script change to your renamed `hb_robot_awp` package).

In full-pose mode only, the baseline attitude is captured when the accepted global reference arrives.
Station roll/pitch relative to that baseline initializes a rotation of the
observed workpiece in the robot planning frame. The physical platform frame is
`HB_carriage`, not the wall-mounted UR base frame. The calibrated camera TF and
physical-platform-to-planning-frame TF supply the frame conversions. Gyro yaw
and the experiment's user-defined zero are not used.

This is **not a pivot-based translation estimate**. Translation starts at zero
in the physical-platform frame, then the whole prior is expressed in the
planning frame. Observable translation/rotation are refined from the selected feature's
reference samples and station cloud. Reference samples select the visible band;
they are projected onto the modeled feature surface before fitting, so the
update can also remove a local surface-depth bias in the initial profile fit.
The section shape is not refitted. A planar patch cannot establish all six
transform components: the solver truncates weak directions and retains the
prior there. It reports rank, fit error, overlap and whether attitude was used.
It can correct lateral displacement when the visible geometry constrains it;
a feature with no lateral structure cannot provide a measured lateral shift.

`use_attitude_prior: true` is the default. `require_attitude_prior: false` permits
the same bounded visual fit with the nominal pose when either attitude is
missing. Set `require_attitude_prior: true` to require both samples. If the
attitude estimator restarts/recalibrates, establish a new global reference before
using it as a prior; do not reuse a baseline across estimator restarts.

## Scene bookkeeping and recovery

No local correction is published as TF, a WorkpieceReference, a global scene
diff, or a TaskState version change. It transforms the workpiece object only in
detached scenes passed directly to the planning plugins. The surrounding
environment remains from the live global parent. Planning/execution checks
still require matching global geometry, pose, scene, reference and environment
identities. Changing any of those invalidates the local context.

The local context contains its source plan, feature, parent versions, correction,
station, fit diagnostics and retained home trajectory. It is returned by the
action, published on `/cut_profile/local_context`, and attached to saved kerf
observations. Record that topic along with normal evidence/trajectory topics.
This is live session state, not restart authorization or a persistent trajectory
replay mechanism.

Return-home paths are checked against both the corrected and nominal workpiece
scenes because the correction is only supported near the station configuration.
The cut process must stay near its original joint path; the short station edges
must remain within the configured station joint neighbourhood.

- Failure/rejection **before station motion** does not consume the original cut.
- Failure after station motion but before cutting retains an interrupted motion
  record. Use the normal contained `/task_session/recover` flow and recovery
  approval to return home. This does not increment the physical cut epoch or
  invent kerf evidence. `RECOVERED_PRECUT` then returns to feature selection.
  The original uncut feature can be selected again;
  an operator-rejected feature remains rejected.
- Failure during a localized cut retains its local correction for recovery and
  later inspection. Recovery plans from the actual stopped robot to the corrected
  retract, then reuses the cut-approved corrected retract -> original retract ->
  saved station route. It finishes at that feature station, not inspection_home.
  InspectKerf acquires there and subsequently returns home. Already being at the
  station produces checked holds instead of moving away and back. Recovery still
  requires its approval, torch OFF, height HOME, live supervision and final stop.
  Recovery does not erase the cut attempt or imply separation.
- Failed post-cut acquisition remains `NEEDS_INSPECTION`; the existing retry or
  defer-feature protocols apply. A retry reuses this feature's stored station.
- A changed global reference/scene blocks reuse. Replanning is required.

Turning the option off restores the existing nominal feature workflow. It does
not weaken the production supervision, height watchdog, approvals or torch gates.

`RecoverCut` now distinguishes `home_reached` and `station_reached`, with
`local_context_id` for the latter. Rebuild hb_robot_interfaces, hb_robot_skills
and hb_robot_task_planner together and restart their consumers. The BT accepts
station recovery only for the matching localized feature after a cut attempt;
uncut/pre-localization failures still return home before retrying their original
plan. A station result must never be reported as a home result.

Before adjusted-cut approval, the stored inspection-to-home route is checked
against nominal and corrected scenes. If necessary, the reverse of the original
home-to-station route is tried. If neither retained route is valid, adaptation
fails before cutting. InspectKerf rechecks collision validity before use and
reports the failed leg and nominal/corrected scene predicate. It does not apply
a fresh direct-transit detour limit to concatenated, already checked retained
legs that deliberately pass through the original retract.

Expected logs after a localized cut fault: `[CUT RECOVERY REUSE]`, then
`[CUT RECOVERY] ... home=0 station=1 ... accepted=1`, followed by InspectKerf's
`[KERF ROUTE REUSE] already_at_target=1 target=inspection_station`. Inspection
retains its existing approval, acquisitions and later return-home operation.

### InspectCut freshness and retry

InspectCut uses `/platform_supervision` through the persistent
`inspect_cut_server_supervision` node, with a separate ROS context and executor
from RGB-D acquisition, cloud publication and action results. It does not
subscribe to TaskState or torch status. The BT still owns live task admission
and downstream evidence/version validation. The server checks the goal/local
context identity, actual robot start and current collision scene.

Every motion waits for stable platform supervision. During outstanding motion,
including action acceptance, a 50 ms monitor interrupts on unstable/invalid
platform supervision or a receive gap exceeding the client's existing 750 ms.
STOP is repeated while interrupted execution is outstanding; restoration of
stability cannot automatically resume an interrupted motion. While stationary,
the existing stability waits and stable-at-acquisition checks remain. Operator
cancellation remains available throughout acquisition and approval.

Station acquisition retries individual camera timeouts until
`max(goal.samples_per_viewpoint, min_capture_frames)` distinct valid observations
have been integrated. The launch default remains eight. There is no overall
station acquisition deadline. `min_feature_points` is a diagnostic density
target, not an additional completion gate: sparse evidence is evaluated as
unknown, never automatically as open. Empty kerf clouds still fail acquisition.
The retired `station_capture_timeout_s`, `max_capture_frames` and
`task_state_timeout_ms` overrides are ignored with a startup warning.

This matches InspectProfile's persistent acquisition approach without changing
InspectProfile, production TaskState, the BT, or cut/height watchdogs. Note that
PlatformSupervisionClient itself does not command STOP: InspectCut's motion
monitor does. InspectProfile's local blocking execute call has no equivalent
internal platform polling; cancellation there may come from its caller.

`[KERF INTERRUPT]` reports the platform reason and active phase for motion faults.
Slow cloud/observation sends produce `[KERF PUBLISH
DELAY]`; their durations also populate `/inspect_cut_server/timing` publication
fields. The timing role is `inspect_cut_platform_motion_monitor`; TaskState
arrival/callback fields are no longer populated by this server.

The private inspection planner declares the launch pipeline parameters before
loading the selected plugin. `[KERF PIPELINE]` reports the pipeline, plugin and
planner. Missing configuration fails explicitly rather than selecting an
arbitrary installed planner. OMPL request adapters still follow the launch YAML.

`NEEDS_INSPECTION` confirms containment, not arrival at inspection home. The
existing `/task_session/inspect` command repeats inspection from the
actual robot state and reuses the saved local station/home path; when already
at the station it skips the redundant transit. Home remains mandatory before
success. Preserve the running BT and cut server if restarting only InspectCut,
because they retain the feature and corrected recovery context. Do not restart
an inspection node while an action or robot motion is active.

## Local capture diagnostics and RViz clouds

"Coverage" concerns only the selected flange or web. It does not require a full
profile in the station image. The fitting crop is a 50 mm half-band along the
extrusion axis, with normalized feature extent -0.15 to 1.15. The reference
surface margin is 15 mm; the observed margin around the attitude-shifted feature
is 50 mm. These are `relocalization.axial_half_band_m`, `reference_margin_m` and
`observed_margin_m`. Widening them can include adjacent surfaces; inspect the
clouds before changing them.

`[CUT LOCAL CAPTURE]` reports the feature, failed gate(s), fresh-frame count,
minimum/preferred frames, reference and observed voxel counts, raw point counts,
acquisition wait and point-processing times, crop limits, RGB-D receiver counts
and TF failures. Individual ICP failures report correspondences, rank, residual,
overlap and correction bounds. `/cut_profile/relocalization/status` retains the
latest explanation, including whether the fit was accepted.

Add PointCloud2 displays in RViz with fixed frame `world`, durability **Transient
Local**, and RGB8 coloring:

| Topic under `/cut_profile/relocalization/` | Meaning |
| --- | --- |
| `reference_cloud` | Blue: nominal source; direct model samples in `model_surfaces`, projected accepted-reference samples in `reference_projected`. |
| `observed_cloud` | RGB: latest station camera observation, before the feature fitting crop. |
| `fit_cloud` | Magenta: accumulated observed points actually supplied to ICP. |
| `prior_cloud` | Orange: source at its initial correction (identity in modes 0/1; optional attitude prior in mode 2). |
| `aligned_cloud` | Green: final fit, or rejected ICP candidate; check `status` for acceptance. |

These are retained snapshots, published at acquisition/fit boundaries, not an
image-rate stream. Each diagnostic cloud is capped at 50,000 displayed points;
that cap does not thin the cloud used for fitting. New measurements first clear
the previous snapshots. The observation and fit crop are published before
coverage rejection, so an empty crop cannot hide an offset visible in the raw
observation. A failed acquisition leaves `aligned_cloud` empty; a rejected ICP
candidate is visualization only and never authorizes a corrected cut.

## Model-surface registration strategy

`relocalization.registration_strategy` is independent of `relocalization.correction_mode`.
The default is `model_surfaces`; `reference_projected` preserves the previous fitter.
Mode 1 remains the default: XYZ translation with exactly fixed rotation and no attitude prior.

```bash
ros2 launch hb_robot_bringup skills.launch.py relocalize_cut:=true \
  relocalization_correction_mode:=1 \
  relocalization_registration_strategy:=model_surfaces
```

Restart skills and compute fresh plans after changing either option. The BT still
uses `relocalize_cut:=true`. Approval, motion supervision, private-scene checking,
and recovery keep their existing protocols and watchdogs.

The accepted reference cloud comes from the workpiece cluster extracted from
InspectProfile's fused scene cloud. The new strategy uses its identity and model
pose but does not use those old points to define sampling density or coverage.
It uniformly samples the physical selected model face and the adjoining faces
near its true profile edges, over the existing axial band. The calibrated TCP
standoff is not part of this source geometry. Camera-facing and self-occlusion
checks exclude hidden model surfaces; image bounds only mask visibility.

The fit associates model samples with observed points whose measured normals
agree with the model face. Its residuals use ideal face normals, and each
supported face has equal total weight. This prevents many flange-interior
pixels from drowning narrow side-face evidence. Side faces require at least
`model_min_unique_matches` distinct observed points and 15% sample support.
A surface fit alone cannot establish lateral alignment. Unsupported directions
retain their prior values, with `lateral_supported=0` reported explicitly.
There are no artificial end caps at the axial crop, and no claimed translation
measurement along the extrusion from that crop. Mode 0 still performs the
one-dimensional depth fit; mode 2 allows rotation with its existing bounds.

`[CUT LOCAL MODEL FACE]` reports selected/adjoining face support and RMS;
`[CUT LOCAL MODEL]` reports side-face evidence and cross-feature observability.
Accepted status includes these diagnostics. All supported faces must meet the
existing RMS bound, and the selected face must meet existing count/overlap gates.
No hidden fallback switches back to the previous registration strategy.

Clouds under `/cut_profile/relocalization/` retain their existing topics:
`reference_cloud` is now the sampled nominal geometry, `fit_cloud` remains the
magenta observed target, and `aligned_cloud` is the corrected model. The new
`model_side_cloud` (yellow) and `matched_side_cloud` (cyan) expose the geometry
and measured returns supporting lateral alignment. Use RGB8 coloring. These
are bounded, retained diagnostic snapshots, not image-rate streams.

Defaults: model sample spacing 2 mm, adjoining face extent 15 mm, normal agreement
0.60 rad, minimum unique matches 12. The source is capped at 50,000 samples.

## Validation and first-run diagnostics

All six packages were built and installed on the Jetson on 2026-11-29.
The focused tests passed: six registration/private-scene cases, nine local-cut
recovery cases, eleven recovery-tree cases, and eleven attitude filter/publisher
cases (37 total). The attitude tests used an isolated localhost ROS domain.
Installed message serialization, launch Python/XML, BT XML and executable library
resolution checks also passed. No robot motion or live RGB-D acquisition was run;
fit thresholds and station reachability still need validation on the workpiece.
The existing camera stack produced mixed OpenCV 4.5/4.8 linker warnings.

The pre-deployment source backup is at
`/home/zk-pac/ros2_pac_ws/.codex_relocalize_20261129/backup`.
The same directory's parent contains `build.log`, `backup_manifest.json` and
`test_summary.json`. The deployed launch defaults remain `relocalize_cut=false`;
existing Jetson inspection tuning and production watchdog settings were retained.

For the first run, watch these messages:

- `[CUT STATION]`: chosen feature/station and its approach/retract joint distance.
- `[RELOCALIZE APPROVAL]`: station transit is waiting for operator approval.
- `[CUT LOCAL FIT]`: attitude-prior use, observable rank, residual, overlap,
  displacement and rotation of the accepted correction.
- `[KERF REUSE STATION]`: confirms post-cut inspection uses the saved joints.

Record `/cut_profile/local_context` and `/rosout` alongside the normal inspection
observations/evidence. A low observable rank means some transform directions
remain prior-dependent; a small residual alone is not proof of a fully measured
six-degree-of-freedom pose.
# Recut reuse

Independent recuts retain the original feature's corrected executable, station,
local measurement and checked station transits. The residual is cut from the
stored joint path using geometric progress, with interpolated endpoints and new
stopped timing. It never uses elapsed time or waypoint index as the cut coordinate.
The retained path prefix/suffix connect to the residual with torch OFF and height
HOME; the original approach/retract and return-to-station routes remain in use.
Only a missing actual-position-to-saved-start connection invokes a planner.

Every retained and assembled path is checked against the current private scene;
changed geometry/pose/scene identities invalidate reuse. An invalid retained path
reports its phase and collision pair instead of silently starting another global
graph search. The subsequent RelocalizeCut action validates the same correction
without acquiring new images, changing the correction, or moving the station.
ExecuteRecut still requires its own approval and all existing execution watchdogs.
Logs: `[RECUT REUSE]` and `[RELOCALIZE REUSE]` identify the retained parent, interval,
connection work and approval requirement.

## Stationary station and transit planning

Camera stations, PTP transits and retained station routes are stopped-to-stopped
motions. A waypoint from a timed laser sweep is used only for its joint pose:
`motion::stationaryState` copies its kinematics and sets velocity/acceleration
to zero, removing effort. It never mutates the measured sweep or proves that the
physical robot is stopped. Existing live stationary checks still govern execution.
Guided-route assembly, OMPL simplification and residual/home-route retiming also
discard inherited derivatives before computing new timing. Reversal and splice
checks continue to reject routes whose computed boundary velocities are nonzero.

`relocalization.station_joint_radius_rad` defaults to **2.5 rad**. It is the maximum
unwrapped per-joint distance outside the approach/retract joint envelope, not a
camera-angle tolerance or permission for a looping route. The web trace contained
fully framed views around 2.22 rad that the previous 1.25 rad envelope rejected.
The 1.65 rad camera-to-laser allowance, adjacent joint-step limits, collision
checks, 2 rad excess-travel rejection, approval and watchdogs are unchanged.
`[CUT STATION BOUNDARY POLICY]` reports the loaded policy at startup; existing
`[CUT CAMERA AT LASER]` logs retain the actual envelope distance and rejection.


## Full-feature flange recut entry

A retained recut covering the original flange interval `s=[0,1]` uses the same
configured inboard and back-cut geometry as an original flange cut. With current
defaults this is 8 mm inboard, 8 mm back-cut, and one forward-only re-entry at
9 mm from the original entry edge; the 3 mm tail and checked return are retained.
The interval is tested in original-feature coordinates, independent of execution
direction. Partial flange recuts (including intervals touching only one edge),
web recuts and missing interval metadata retain forward-only residual entry.
Zero inboard distance still disables the flange entry recipe.

Full-flange recuts retain the existing residual arc-recovery contract: one retry,
no inspection between attempts, and a checked torch-OFF exit with unresolved
process evidence after retry exhaustion. Approval, collision checks, watchdogs,
and saved station/transit reuse are unchanged. `[RECUT RETRY PLAN]` now reports
`entry_policy`, actual inboard/back-cut/re-entry distances and retry availability.


### Process evidence accounting (2026-12-13)

Spatial process evidence uses timestamp-aligned measurements only while torch
output is ON. OFF recovery, re-entry connections, retracts and tail returns do
not count as assessed failed cutting and break the interpolation chain. An ON
sample with measured transfer failure or valid out-of-policy voltage still
provides negative evidence. A complete attempt with no dispatched cut retains
the explicit no-cut result.

Rejected/stale positions remain missing, including short gaps between otherwise
fresh samples. A later dispatched recut supersedes older negative evidence only
inside its requested interval; previous positive cutting evidence is retained.
Missing coverage is not normalized into success. The existing unknown-bin recut
policy, voltage thresholds, 250 ms evidence bounds and motion watchdogs remain
unchanged. Startup logs KERF PROCESS ACCOUNTING version=2.
