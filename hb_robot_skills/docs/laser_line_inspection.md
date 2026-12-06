# Selectable kerf inspection measurement

`inspect_cut_server.measurement_strategy` selects `laser_line` (default in the measurement YAML) or
`rgbd`. It is selected at startup; restarting skills changes the strategy.
The existing action goal and feature/local-context lineage select the geometry.

## Route and approval

- `rgbd`: one frontal station per feature, repeated stationary RGB-D integrations,
  then the existing return route. The legacy multi-camera-station sweep is retired.
- `laser_line`: the same frontal station and RGB-D integrations, followed by
  station -> laser start -> linear measured traverse -> same station. Then the
  existing home route executes. This is an additional measurement subroutine,
  not a replacement for the recovery station or the RGB-D diagnostic overlays.

The whole route, including all laser legs, is planned and collision-checked before
`/approve_inspect_cut_motion` is offered. Both `/display_planned_path` and
`/inspect_cut_server/display_planned_path` include every leg in execution order.
There is no new trajectory planning after approval. Latest scenes and actual start
states are checked before each leg. A motion failure stops the subroutine and
uses the existing inspection failure/recovery workflow; it does not automatically
run a return leg after cancellation.

The frontal optical-axis, incidence and full-feature framing policy applies to
saved stations too. Free camera roll does not permit a grazing view. The laser
has a separate calibrated pose: its beam faces the selected surface normally,
and its line spans across the kerf while the robot traverses along the feature.
In the CAD frame this means +X points into the surface and +Z is perpendicular
to the cut tangent. Roll about +X is fixed throughout the measured leg: only
two branches, 180 degrees apart, are considered. Reversing the line preserves
gap-width geometry; the planner never changes branches within a sweep. Entry
and return transits can reorient between the RGB-D station and this laser pose.

## Required sensor mounting

Before enabling laser motion, add the measured mount and housing collision
geometry to the robot description. `laser_line.sensor_frame` must be an actual
URDF link fixed to the same tool assembly as `camera_link`. External TF alone is
not sufficient for this planner. Do not add an identity transform to make it pass.

For this measurement frame define the origin at the sensor's optical measuring
reference, +X toward the measured surface, and +Z along the projected laser line.
The driver must publish that same frame name. Use the manufacturer's dimensional
drawing and a mount calibration to establish it. Preserve the CAD mount in
`hb_sensors_macro.xacro`; both planning and evidence mapping use these CAD axes
directly, without an extra optical-frame rotation. Confirm the installed pose
and add the actual sensor housing collision geometry before setting
`laser_line.mount_calibrated: true`. Laser mode refuses to
start when this installation confirmation is false. RGB-D mode does not depend on this flag.
When the URDF publishes this transform, disable the Baumer launcher's optional
static-transform publisher so the frame has only one TF authority.

## Configuration

Defaults are in `config/inspect_cut_measurement.yaml`:

| Parameter | Default | Meaning |
|---|---:|---|
| `laser_line.standoff_m` | 0.220 | Surface-to-sensor reference distance; allows for the protruding torch |
| `laser_line.speed_m_s` | 0.005 | Maximum nominal traverse speed |
| `laser_line.cartesian_step_m` | 0.002 | IK path sampling, independent of evidence bins |
| `laser_line.max_station_joint_delta_rad` | 1.0 | Maximum unwrapped deviation from retained station |
| `laser_line.in_plane_search_radius_m` | 0.010 | Parallel sweep offsets along the laser line: 0, Â±half radius, Â±radius |
| `laser_line.ik_timeout_s` | 0.030 | Per-waypoint IK slice, also bounded by the existing planning deadline |
| `kerf_bin_width` | 0.002 | Existing feature bin width in metres |
| `laser_line.samples_per_bin` | 3 | Disjoint spatial cells in each bin |
| `laser_line.min_readings_per_cell` | 1 | Accepted readings needed to cover a cell |
| `laser_line.sensor_latency_bound_s` | 0.05 | Assumed sensor/filter latency for mapping uncertainty |
| `laser_line.max_position_uncertainty_m` | 0.001 | Reject less precisely located readings |

Use Baumer gap-width mode (6), STANDARD precision (no temporal smoothing), and a
measuring field/specimen containing only the intended kerf. The width mode does
not report which particular gap inside the line produced the result. A valid
reading therefore cannot independently establish the gap's cross-line position.
The latency bound is an experimental assumption to validate, not a measured
sensor exposure time. Increase it if filtering is enabled; this may reduce valid
spatial coverage rather than silently claiming submillimetre precision.

Planning logs report `forward=+X line=+Z` and the selected `roll_deg` branch.
The evidence mapper uses the same +X ray and checks +Z across the kerf against
the existing `laser_line.max_axis_angle_rad` tolerance. Neither motion watchdogs
nor evidence tolerances are changed by the CAD-axis correction.

The sweep now tries the saved station and the matching cut's midpoint, approach
and retract joint hints (at most four unique seeds). Hints must match cut ID,
profile, planning group/frame and geometry/pose versions. They are IK seeds, not
mandatory transit waypoints. Subsequent IK is seeded by the preceding waypoint.
Both roll alternatives keep +Z on the same undirected laser line; arbitrary roll
or tilt is not sampled. Every sweep retains the entire feature's start/end range
at the configured normal standoff. Only the constant position along the laser
line varies. Existing scene, joint continuity, speed, approval and watchdog
checks still apply, and the measured leg returns to the same saved station.

The selected parallel offset appears in `[KERF LASER MAPPING]` and in the
`KerfLaserProfile.message` field as `planned_cross_track_m`. Sample
`cross_track_m` continues to report the absolute actual ray offset relative to
the original feature. The existing 5 mm cross-track limit now bounds tracking
error about the approved parallel sweep. Each sample's longitudinal coordinate
and bin are still computed from exposure-time TF, not elapsed trajectory time.
The width sensor cannot report which gap within its laser line was measured:
the intended kerf must remain within its usable field, with competing gaps
excluded. A parallel offset does not prove that the intended gap is visible.

Add an RViz **MarkerArray** display on
`/inspect_cut_server/laser_planning_markers` (Reliable, Transient Local) to view
the most recent 80 candidates. `targets` shows start/middle/end sensor positions;
`axes` uses red +X, green +Y, blue +Z. `status` labels give the seed, fixed roll,
offset and outcome. Rejected paths and failed target spheres are red, pending
paths amber, and the accepted `solved_sensor_path` green. These are proposed
poses, not measured robot motion. A new inspection clears the previous markers.

`[KERF LASER SEARCH]` records the search limits. Every candidate logs its branch,
seed, offset, waypoint, normalized position, target coordinates and elapsed time.
Solved-state failures also report pose error, maximum unwrapped station/step
joint deltas and their joint names. Collision failures identify the scene and
contact pair where available. Planning cancellation/deadline is reported for
the active candidate; a complete unsuccessful search retains every candidate's
failure in the result rather than only the final roll alternative.

```bash
ros2 launch hb_robot_bringup skills.launch.py \
  relocalize_cut:=true
```

Edit `measurement_strategy` in the selected measurement YAML to choose the
startup default. An omitted `inspect_cut_measurement_strategy` argument leaves
that YAML authoritative; an explicit `:=rgbd` or `:=laser_line` overrides it.
`inspect_cut_measurement_config:=/absolute/path/config.yaml` selects an alternative
file with an `inspect_cut_server.ros__parameters` block, including its own mode
and mount confirmation. Startup logs show the resolved mode and its source.
The launcher resolves that block into node-scoped parameters so wildcard/named
ROS parameter-file precedence cannot silently restore `rgbd`.
Use `inspect_cut_measurement_strategy:=rgbd` for the stationary workflow. Keep the BT's existing `relocalize_cut` choice consistent; the strategy
is owned by the inspection server and does not require another BT branch.

## Mapping and output

The sweep covers the full selected feature, using its corrected local transform
when present. `FeatureCoordinates` applies the web's 12.5 mm clearance at each
end exactly once, matching the existing cut/evidence convention. Attempted recut
intervals are retained and each sample reports membership; the full-feature
inspection scope does not silently shrink to only the last recut.

Small Baumer messages use a separate ROS context/executor. During the measured
leg, bounded storage retains messages. After returning to the station, exact-time
TF maps each request/reply interval to the moving sensor. There is no latest-TF
fallback and no assignment based on commanded speed or wall-clock path fraction.
The assumed exposure interval spans `request_stamp - latency_bound` to
`reply_stamp`; pose at its midpoint supplies the predicted beam/surface
intersection. Endpoint pose variation supplies a spatial-uncertainty estimate.
The sensor provides no exposure timestamp, so this is explicitly approximate.
This uncertainty describes motion during the assumed acquisition interval only;
it does not include mounting calibration or workpiece-model error.

Each bin is divided into N disjoint cells. A reading belongs to one cell only;
reported cell centres are `(j + 0.5)/N` within the bin. These are not extra robot
stops or the overlapping endpoint/midpoint RGB-D ray stencil. Cell width and
actual valid sample rate determine coverage. Missing cells stay NaN/unknown.

Topics:

- `/inspect_cut_server/laser_samples`: raw width, sensor quality, mapped `s`,
  bin/cell IDs, pose, uncertainty, rejection reason and attempted-interval flag.
- `/inspect_cut_server/laser_profile`: per-feature bin/cell widths and coverage,
  plan/context/epoch provenance, dropped-reading count and sweep completion.
- Existing RGB-D, pixel-overlay, route and timing topics remain available.

The action result additionally carries `measurement_strategy` and `laser_profiles`.
The existing geometric verdict thresholds and platform motion watchdogs are
unchanged. Laser output is gap identification only: it never marks a bin as
through-thickness observed, generates material from a missing reading, declares
separation, or automatically authorizes a recut.

Adding result/message fields requires rebuilding `hb_robot_interfaces`,
`hb_robot_skills`, and action consumers such as `hb_robot_task_planner`, plus
`hb_robot_baumer` and `hb_robot_bringup`. Restart old processes after deployment.
Offline validation does not exercise robot motion or establish a mounting calibration.
