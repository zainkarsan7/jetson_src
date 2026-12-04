# Inspecting how kerf evidence is produced

This revision instruments the existing evaluator. It does not change verdicts,
watchdogs, approvals, ICP, the ray stencil, or recut policy. Torch voltage and
transfer are not inputs to this evaluator. Its scores are rules, not fitted
probabilities of a successful cut.

## Projection: from feature to depth pixel

The RGB kerf_cloud is an accumulated, cropped display cloud. The evaluator does
**not** look for holes in that fused cloud or classify every cloud point.
It reads selected pixels directly from each aligned depth-to-RGB image.

1. Use the requested profile feature's 2-D start/end. For webs, trim 12.5 mm
   from each end to exclude flange junctions. Normalized s=0..1 refers to this
   trimmed interval, including for residual/recut intervals.
2. Make N=ceil(trimmed_length/kerf_bin_width) equal bins (default maximum width
   2 mm). Each bin samples its start, midpoint, and end. Adjacent bins share the
   endpoint sample.
3. Form p_cut=(start+s*(end-start), z=0). Project using the goal's cut pose and
   the **captured frame's** camera pose:

       T_camera_cut = inverse(T_world_camera) * T_world_cut
       p_camera = T_camera_cut * p_cut
       u = round(fx * p_camera.x / p_camera.z + cx)
       v = round(fy * p_camera.y / p_camera.z + cy)

   Read z_depth at that integer pixel. This assumes the supplied K matrix applies
   to the aligned image; this path adds no distortion correction. Diagnostics
   record K, D, distortion model, frames, image dimensions and both transforms.
4. Reconstruct the rounded pixel's ray:

       d_camera = ((u-cx)/fx, (v-cy)/fy, 1)
       measured_ray_distance = z_depth * norm(d_camera)
       d_cut = rotation(T_cut_camera) * normalize(d_camera)

   Compare **ray distance**, not optical Z or feature-normal depth, against the
   first modeled material interval [entry,exit] intersected by the ray.
5. Reject as unknown if the front intersection is more than one bin width from
   the intended feature point, or either material intersection leaves the narrow
   transverse slit (abs(cut_z)>kerf_half_width, default 1 mm). Unsupported model
   intersections, off-image targets and invalid depth are also unknown.
   Intersection uses a straight extrusion with straight boundary segments.
6. With uncertainty U (default 2 mm):

   - OPEN: measured-U > exit.
   - MATERIAL: measured-U > entry AND measured+U < exit.
   - UNKNOWN: everything else, including returns whose uncertainty straddles
     a model boundary. No return never means open space. A nearer occluding
     return is unknown.

The estimated pose selects the pixels **before classification**. A pose error
can select an entirely different surface; there is no local image search to
correct it. A good-looking fused cloud does not validate this correspondence.
The KERF REGISTRATION camera-vs-planned-pose check does not measure the accuracy
of the profile-to-surface fit.

## Executed geometry and overlay comparison

The BT now snapshots the estimate, local context and normalized interval at cut
dispatch, and promotes that snapshot only when the matching result reports
`executed=true`. This includes interrupted arm-cut attempts; it does not prove
arc transfer. Planning/relocalization alone or an approval rejection cannot
overwrite the last executed inspection geometry. After recovery from an
unexecuted recut, inspection restores the preceding executed context.

`InspectCut` and recorded `KerfObservation` carry `source_plan_id`,
`source_execution_version` and `attempted_intervals`. The motion epoch is distinct
from the current observation epoch used for evidence validation. Legacy/direct
goals with no provenance say `source_plan=unknown`; no interval is invented.
Rebuild interfaces, skills and task planner together after this interface change.

The image now shows only the requested feature(s):

- Amber dashed: nominal full feature, recovered as inverse(correction) * corrected
  pose. The correction is left-multiplied in the world frame, not added in profile axes.
- Cyan: corrected full feature centerline and the two modeled slit borders.
- White dotted and `a=` end labels: the last started attempt's s0/s1 interval,
  still normalized to the full feature. Web clearance is applied once before
  interpolation. This shows commanded extent, not how far an interrupted cut got.
- Existing colored dots: actual evaluator samples; labels are bin indices.

These are predicted surface lines, excluding torch standoff and live height
extension. They are not measured TCP traces. `PROJECTION` and `EDGE` report/TSV
rows identify the source plan/epoch and list endpoints in world and pixel space.
An inspection still evaluates the entire required feature after a short recut;
otherwise a small successful repair could falsely verify an incomplete feature.
No verdict thresholds, watchdogs or motion approvals changed.

`diagnostics/rgb/compressed` publishes the same bounded RGB snapshot **before**
annotations. Use it for offline segmentation; annotations themselves are strong
visual features and must not become model input. There is no extra camera
subscription or continuous video publication. Both JPEG topics update per accepted
frame and are capped at 640 pixels wide.

In Foxglove use an Image panel with either compressed topic directly. Leave
Calibration unset and Rectify off: these are display snapshots, and their pixels
may have been resized relative to the original CameraInfo. Add the new clean RGB
topic to the recording command when collecting the next diagnostic run.

## Fusion and the final verdict

- Any MATERIAL ray sets that bin's residual=1, observed=1, confidence=1.
  The bin is **not sampled again** in this inspection. It is sticky evidence,
  not a majority vote.
- Three OPEN rays in one frame set open=1, observed=1, confidence=1.
  A later unknown frame does not erase that state; a material ray does.
- Otherwise the previous bin state survives. Initially it is unknown.
- Shared endpoints and samples rounding to the same pixel are correlated.
  The trace exposes unique_stencil_pixels, duplicate_pixel_reads and PIXEL_ALIAS
  rows. No deduplication has been introduced.
- Dense depth_profile samples use a broader projected feature ribbon and
  provide feature-normal depths for plotting. They **do not vote on bins**.
  Thousands of dense points can therefore coexist with unknown bins.
- Action success means acquisition and return completed. The action's legacy
  interpretation=INCONCLUSIVE is not the BT's final geometric verdict.
- The BT validates identity, geometry/pose/execution versions, local context,
  registration and live geometry authorization, then evaluates bins. Confident
  residual material takes precedence. VERIFIED needs complete open interval
  coverage and through-thickness evidence. Otherwise the result is INCONCLUSIVE.
  Invalid identity/lineage/registration produces INVALID_OBSERVATION.
- allow_sampled_open_verdict=false (default) prevents sampled OPEN bins from
  asserting through-thickness verification. Even all-green rays need not
  yield VERIFIED. The flag and blocking reasons are now visible.
- confidence=1 is a rule flag, **not a calibrated 100% probability**.

## RViz and diagnostic topics

All new topics are under /inspect_cut_server/diagnostics/. Add PointCloud2
displays using **RGB8**, **Best Effort**, **Transient Local**, depth 1 and a
small point size. They are retained snapshots updated per accepted frame.

| Topic suffix | Meaning |
|---|---|
| bin_cloud | Bounded sample of measured dense-ROI returns, colored by the bin of their modeled front intersection. Gray means no assigned bin. |
| class_cloud | The same measured points, colored by classification/rejection. Dense points do not vote on bins. |
| ray_cloud | Exact stencil measurements. Missing returns use explicitly tagged model-target placeholders. Earlier material-triggering rays remain visible with retained=1. |
| bins | MarkerArray of fused bins on the estimated feature; every fifth bin is numbered. Red=material, green=open, yellow=unknown. These are model intervals. |
| pixel_overlay/compressed | At most 640-pixel-wide JPEG showing nominal/corrected feature lines, last-attempt interval and colored sample pixels. Shared pixels overlap. Sticky material bins have no new pixel marks. |
| rgb/compressed | Unannotated version of the same bounded image for offline RGB segmentation. |
| report | Retained text snapshot of frame identity, parameters, transforms, calibration, reason counts, aliases, bins and rays. The final snapshot contains final bins. |
| evidence | Exact KerfEvidence snapshot. During capture registration validity is pending; the final message reflects success/cancellation. |

For the overlay choose /inspect_cut_server/diagnostics/pixel_overlay with
compressed transport in a compatible image viewer. Displays are cleared at
the next goal; the image is marked as awaiting capture.

Category colors:

- green: OPEN, measured return confidently beyond the modeled back;
- red: MATERIAL, return confidently inside modeled material;
- yellow: UNKNOWN, model-boundary uncertainty;
- cyan: UNKNOWN, return before modeled material;
- violet: UNKNOWN, ray leaves the slit;
- magenta: invalid/missing depth (only sparse ray_cloud uses placeholders);
- gray: model/feature/FOV exclusion.

Cloud fields expose bin_id, s, classification (0/1/2), reason, within_kerf,
measured_valid, range_m, entry_m, exit_m, uncertainty_m, role (0=measurement,
1=model placeholder), retained, and sample_age_s. Colors never change a bin.

Reason IDs, in order 0..13:
behind_camera, outside_image, no_model_interval, wrong_front_face, outside_slit,
invalid_depth, before_model, boundary_uncertain, beyond_back, inside_material,
grazing_view, outside_feature, other_surface, outside_band.
The reason is the first failed gate: an outside-slit ray may also lack depth.

Dense displays sample only the projected ribbon ROI and configured pixel stride,
not the whole camera image. A deterministic reservoir limits displayed dense
points to 6000 per frame; reason counts include all visited ROI pixels.
This cap does not limit evidence integration.

## Logs, files and controls

The skills launch enables diagnostics with verbosity 2:

    ros2 launch hb_robot_bringup skills.launch.py relocalize_cut:=true kerf_diagnostics:=true kerf_diagnostics_verbosity:=2

Verbosity: 0=topics/files only, 1=frame summaries, 2=also bin tables,
3=also every stencil ray in rosout. Every stencil ray goes into the TSV file at
**all verbosity levels**; level 3 is usually unnecessary console load.

One file per action is written to ~/.ros/kerf_diagnostics/. KERF DIAGNOSTICS logs
the full filename. Each FRAME block identifies its observation timestamp,
station/sample, cut/feature/execution/context and contains:

- REASON: full stencil and dense counts;
- PIXEL_ALIAS: repeated pixels and referring bin/sample IDs;
- BIN: normalized interval, class, fractions, rule confidence, thickness flag,
  and whether it was updated or retained;
- RAY: bin/sample, s, pixel, class/reason, measured/entry/exit distances, slit
  flag, entry offset, axial excursion, and intended cut-frame target;
- FINAL: acquisition validity/message and final bin table.

Files contain no RGB-D image payloads. They persist across runs: archive old
traces when no longer needed. Set the node's kerf_diagnostics_directory parameter
to an empty string to disable files; kerf_diagnostics=false disables all new
outputs. kerf_diagnostics_cloud_points controls the display cap (100..50000).

KERF VERDICT in the BT now gives the actual rejection/decision reason, incomplete
bins, missing thickness flags, low-confidence bins and interval gaps.
KERF RESIDUAL still gives merged recut intervals in original normalized feature
coordinates. KERF DIAGNOSTIC DELAY flags work taking over 250 ms. Diagnostic
publication/file errors are logged without failing inspection.

The existing plot_kerf_depth.py plots feature-normal depths versus s and fused
bin states. Read it alongside the sparse pixel/ray trace; its many dense samples
are not the votes behind those bin states.

First check projection and transforms, then ray reasons, retained bin history,
and the BT reason. A future telemetry-conditioned policy needs explicit handling
of commanded ignition, qualified transfer, travel coverage and partial attempts.
This revision does not infer successful cutting from voltage or change policy.
