# Offline cut and inspection planning debugger

`cut_planning_debugger` calls the existing C++ CutPlanner, process sampler,
CutGraphPlanner, transit portfolio, flange entry/tail helpers, CutRelocalizer
station search, and laser sweep planner. It uses in-process MoveIt planning
plugins with a detached PlanningScene. It does not send planning or execution
actions to the live skill servers. A MoveGroupInterface instance only builds
requests; its unused action clients are namespaced under
`/planning_debug/no_execution`.

No robot bringup, controllers, MoveGroup server, BT, TaskState, platform monitor,
camera, height bridge or torch node is needed for replay. ROS domain **217** is
reserved for this debugger and its WSL viewer. Production QoS, watchdogs,
approval and CPU affinity are unchanged. These results cannot authorize motion.

## Inputs

A fixture contains `manifest.json`, `scene.cdr` (full PlanningScene),
`estimate.cdr` (ProfileEstimate), `camera_info.cdr`, `camera_extrinsic.cdr`
(camera link from RGB optical frame), and ideally `robot.urdf` / `robot.srdf`.
The snapshot preserves collision objects, robot state, attached objects, ACM,
link padding and fixed transforms. The launch verifies file checksums. The
installed kinematics/planning plugin configurations remain in use; run parameter
files identify them. Sampling is stochastic, so the same fixture is not a promise
of a bit-for-bit identical route.

While the live system is stationary, a read-only snapshot can be made in the
**production** ROS domain:

```bash
ros2 run hb_robot_skills planning_debug_snapshot.py --output ~/ros2_pac_ws/planning_debug/my_fixture
```

It needs a committed workpiece, latched `/profile_inspection/accepted_estimate`,
RGB CameraInfo, fixed camera TF and MoveGroup's read-only services. It never
captures a bag or commands motion. For a bag with no full scene:

```bash
ros2 run hb_robot_skills planning_debug_snapshot.py --bag /ssd/data/MY_RUN/bag --output ~/ros2_pac_ws/planning_debug/bag_inputs
```

This is deliberately labelled **workpiece-only**. To run it you must explicitly
set `allow_generated_workpiece:=true`; a configurable, synthetic profile extrusion
is used and there are no environment obstacles. It cannot reproduce obstacle
failures from that recording.

The initial `fixture_20261210` combines a current environment snapshot (47 scans,
2,660 occupied voxels) with the accepted IPN estimate from the 13:32 recording and the previously saved IPN collision mesh. Its measured/configured extrusion extent is retained.
Its manifest records both sources. The captured environment includes the beam
because the pre-profile capture did not mask it. Overlap between those voxels
and the idealized workpiece is a diagnostic limitation, not proof that
the current physical scene is unreachable. The raw fixture is preserved. `fixture_20261210_workpiece_only` is a clearly labelled control with environment obstacles removed offline, for separating intrinsic IK failures from obstacle constraints; it is not a full-scene feasibility result.

## Run on Jetson

```bash
source ~/ros2_pac_ws/install/setup.bash
ros2 launch hb_robot_bringup cut_planning_debugger.launch.py \
  fixture:=$HOME/ros2_pac_ws/planning_debug/fixture_20261210 \
  autorun:=true
```

The launch sets domain 217 for the debugger. In another terminal:

```bash
ROS_DOMAIN_ID=217 ros2 service call /cut_planning_debugger/plan std_srvs/srv/Trigger '{}'
ROS_DOMAIN_ID=217 ros2 service call /cut_planning_debugger/cancel std_srvs/srv/Trigger '{}'
```

Cancellation is cooperative between bounded planning calls. No hard real-time
cancellation guarantee is claimed. `autorun:=true` starts immediately;
`run_once:=true` plans and exits (0 complete, 2 incomplete, 1 startup error).
An incomplete graph is retained for diagnosis, not discarded.

For parameter experiments, copy `planning_debugger.yaml` and pass
`config:=/absolute/path/debug.yaml`. The file uses
`cut_planning_debugger.ros__parameters`. The launch imports existing transit,
relocalization and laser planning parameters first. Debug overrides are last.
An optional `features: [top_flange]` restricts geometry generation before solving,
so failure of a different feature cannot hide the feature under investigation.
With no filter, production's choice of one web side is preserved.

The generated workpiece has configurable `generated_workpiece_half_length_m`;
its extent is **not** recovered from an estimate alone. A full committed collision
object is preferable. The snapshot's current robot state is retained for non-arm
joints and attachments; independent cut routes start at the selected SRDF
`inspection_home_state`, as in production. A colliding home is an explicit failure.

## WSL RViz

The installed WSL shortcut is `bash ~/.rviz2/planning_debug/start.sh`.
It preserves the existing software-rendering settings. For another workstation,
with its workspace sourced, run the provided script (no GUI rebuild needed):

```bash
python3 /path/to/hb_robot_skills/scripts/planning_debug_rviz.py \
  --config /path/to/hb_robot_skills/config/planning_debugger.rviz
```

It fetches only URDF/SRDF once from the isolated debugger and launches RViz on
domain 217. It waits up to 60 seconds for discovery. It does not load the motion
approval panel or poll live TaskState. WSL needs the existing robot-description
mesh packages and MoveIt RViz plugins.

RViz shows:

- `/cut_planning_debugger/scene`: captured collision geometry and robot state.
- `/cut_planning_debugger/graph`: amber cut/transit candidates, red rejected
  station/IK candidates, green validated route legs. Namespaces separate stages.
- `/cut_planning_debugger/laser_candidates`: desired sensor axes, failed waypoint,
  predicate, solved sensor path; CAD +X sensing / +Z laser-line mapping retained.
- `/cut_planning_debugger/candidate_robot`: most recent IK candidate (disabled by
  default to avoid confusion with the snapshot robot).
- `/cut_planning_debugger/preview`: latest validated leg, animated.
- `/cut_planning_debugger/trajectories/run_<id>/<feature>/<phase>`: individual latched
  previews, separated by run so old routes cannot masquerade as new results. Change the Trajectory display topic to inspect one leg repeatedly.

Candidate markers are bounded and refreshed at most 4 Hz; validated route markers are retained across all features; the event file retains
all observed decisions. Labels are actual candidate poses, not a schematic layout.
Green means collision-validated in this fixture, not permission to execute.
Conditional re-entry is published separately, not concatenated as if it always
followed a successful cut. Tail-return and saved station/home legs are separate.

## Saved results and interpretation

Each run creates `<fixture>/results/<run-id>/` (override `output_dir`):

- `events.jsonl`: geometry/collision, process rejection counts, transit planner
  returns, station predicates, laser candidate/waypoint failures and feature result.
- `result.json`: scope, solved/requested feature count and overall failure.
- `parameters.txt`, `fixture_manifest.json`, `scene.cdr`, `estimate.cdr`.
- `<feature>_<phase>.cdr`: DisplayTrajectory with start state for every saved leg.
- `<feature>_laser_route.cdr`: full route, checked with InspectCut's reuse rules.
- `<feature>_context.cdr`: saved station, optical pose, home route and identity.

The initial harness exercises nominal planning at the supplied pose. It does not
simulate RGB-D registration or invent a relocalization correction. A production
planner rejection is a valid debugger outcome. In particular, insufficient IK
samples do not establish physical unreachability. Compare the specific candidate,
collision pair, waypoint, branch limit and planner return before tuning anything.

## Initial validation (10 December)

The installed harness started with no live MoveGroup or supervisor and only its
namespaced, unused action feedback/status subscriptions. The current-scene replay
found complete cut/camera/laser graphs for both flanges. The right-web search
produced first-waypoint `station_allowance_exceeded` and `ik_search_no_solution`
results. It was canceled deliberately to test cancellation, not declared
unreachable. The cancel service replied in about 1.5 ms and the worker retained
its partial graph. The result is under
`fixture_20261210/results/1796931118178225538` on the Jetson.

The WSL viewer loaded the captured obstacles and robot, and animated validated
legs. A late volatile subscriber received both scene and trajectory. Fixture
serialization/error-handling tests passed (3/3). This validates the debugging
workflow, not physical clearance or executability on the live robot.

After the marker update, the final top-flange-only replay completed 1/1 at
`fixture_20261210/results/1796931461577959964`. All 180 published laser markers
had unique namespace/ID pairs; the final preview contained 487 trajectory points.
The runtime feature filter was then restored to all features. The isolated
read-only scene service and late-subscriber delivery were verified again.
