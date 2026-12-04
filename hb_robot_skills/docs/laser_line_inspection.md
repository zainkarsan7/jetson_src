# Selectable kerf inspection measurement

`inspect_cut_server.measurement_strategy` selects `rgbd` (default) or
`laser_line`. It is selected at startup; restarting skills changes the strategy.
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

## Required sensor mounting

Before enabling laser motion, add the measured mount and housing collision
geometry to the robot description. `laser_line.sensor_frame` must be an actual
URDF link fixed to the same tool assembly as `camera_link`. External TF alone is
not sufficient for this planner. Do not add an identity transform to make it pass.

For this measurement frame define the origin at the sensor's optical measuring
reference, +Z toward the measured surface, and +X along the projected laser line.
The driver must publish that same frame name. Use the manufacturer's dimensional
drawing and a mount calibration to establish it. `hb_sensors_macro.xacro` contains
an explicitly provisional `camera_base_to_baumer` joint: 80 mm along camera-base
+Y, with +Z provisionally pointing along camera-base +X. It has no housing geometry.
Replace that pose and add the actual housing before setting
`laser_line.mount_calibrated: true`. The default is false; laser mode refuses to
start with an unconfirmed mount. RGB-D mode does not depend on this flag.
When the URDF publishes this transform, disable the Baumer launcher's optional
static-transform publisher so the frame has only one TF authority.

## Configuration

Defaults are in `config/inspect_cut_measurement.yaml`:

| Parameter | Default | Meaning |
|---|---:|---|
| `laser_line.standoff_m` | 0.180 | Surface-to-sensor reference distance |
| `laser_line.speed_m_s` | 0.005 | Maximum nominal traverse speed |
| `laser_line.cartesian_step_m` | 0.002 | IK path sampling, independent of evidence bins |
| `laser_line.max_station_joint_delta_rad` | 1.0 | Maximum unwrapped deviation from retained station |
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

```bash
ros2 launch hb_robot_bringup skills.launch.py \
  relocalize_cut:=true inspect_cut_measurement_strategy:=laser_line
```

Use `inspect_cut_measurement_strategy:=rgbd` for the existing stationary workflow.
`inspect_cut_measurement_config:=/absolute/path/config.yaml` supplies other laser
settings. Keep the BT's existing `relocalize_cut` choice consistent; the strategy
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
