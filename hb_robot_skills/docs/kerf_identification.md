# Kerf identification owned by InspectCut

Production InspectCut calls the shared numerical engine synchronously in its own
process after `CroppedRGBDAcquisition::acquireAfter`. The C++/Python boundary uses
in-memory ROS serialization; it has no DDS observation/result round trip, frame
acknowledgement, retry publication or separate identifier process. The platform
receiver and motion watchdogs remain independent and unchanged.

`skills.launch.py` enables this with `kerf_identification:=true` and no longer
starts `kerf_identification_node.py`. That executable remains an optional offline
replay adapter; do not launch it beside production InspectCut.

## Evidence and geometry

Each unique exposure includes aligned RGB/depth, intrinsics, exposure-time TF,
corrected feature coordinates and exact inspection/attempt lineage. The engine
projects a metric ribbon into RGB using the camera distortion model, then uses
contrast, local depth and bounded trace continuity to locate kerf-like support.
Depth uses unique source pixels and a measured local shoulder plane, not an
idealized back face. These measurements do not establish through-thickness
separation. Existing normalized feature coordinates and web-end offsets remain.

The three-frame RGB localization threshold is unchanged. Failure to locate an
image trace is a valid result, not an acquisition or transport failure. The
fallback is the current corrected planned line, labelled **projected, not
observed**. A found trace updates diagnostic location only; it does not change
robot paths or the global scene.

Laser profiles are passed directly from the completed sweep to local inference.
The remaining external input is the small, scoped cut-process history, received
independently of action traffic. The engine returns typed per-bin results to
the action directly. Large diagnostic messages are optional asynchronous
outputs, not acknowledgements. Slow subscribers may lose intermediate snapshots;
full geometric rows remain in the local TSV.

## Operational per-bin rule

Configuration remains in `config/kerf_identification.yaml`, selected through
`kerf_identification_config`. Raw analog support is currently **2-6 V**, with
acceptance threshold **0.8**. The voltage band and all verdict thresholds are
unchanged by the ownership revision.

P is spatial process support and G is assessed gap-cell support. The default
`support_policy: gap_weighted` uses **S = 0.8 G + 0.2 P**, configured by
`gap_weight: 0.8`; `minimum` restores the previous S=min(P,G) rule. Complete
gap support can therefore pass despite out-of-band or missing voltage. Missing
coverage contributes uncertainty, not an invented reading: the lower bound is
the measured weighted support, and the upper bound adds the weighted uncovered
fractions. Green requires lower >= 0.8, red requires upper < 0.8, otherwise grey.
The policy and weight travel with each identification so the BT independently
checks the same rule.
Green means supported kerf, red means assessed insufficient support, and grey
means insufficient observations. Verdict intervals split at laser-cell boundaries:
with two supporting cells and one reporting no edge, the latter remains a recut
candidate even when averaging the whole bin would pass.
A missing reading is not a zero-width measurement or a measured no-edge result.

The BT and InspectCut share the same operational evaluation: green bins remain
accepted, while **red and unknown bins both become recut candidates**. Unknown
remains grey in diagnostic data; it is not relabelled as observed material or a
zero-width gap. Adjacent candidates merge into normalized `s0–s1` intervals;
green gaps between candidates are preserved. An entirely unsupported edge yields
one full `[0,1]` recut interval. A completed attempt with no dispatched cutting
path supplies known zero process support; missing or truncated history does not.
This follows the existing coverage algorithm without a separate image-dependent
pre-cut verdict branch. P/G/S are coverage indices, not probabilities.

## Endpoint and approval

`return_station_for_recut` defaults to true. During independent single-feature
inspection, evidence is finalized at the station after the RGB-D integrations
and any approved laser round trip. When that evidence requires recutting, the
approved home leg is skipped, and the actual station state and platform stability
are confirmed. Otherwise the approved home leg runs.

This selects the inspection endpoint only. The BT still validates current
geometry, plans the residual from actual current state using the parent plan,
and requires the existing recut/relocalization approvals. Collision checks,
tilt constraints and watchdog durations remain unchanged.

The BT attempts all residual intervals from one inspection before inspecting
again. Every interval has its own approval and at most one forward-only retry
after fresh, corroborated arc loss or height SEARCH_END. The retry increment is
`flange_retry_extra_inboard_m` (also used for web residuals), clamped within the
residual; recuts do not repeat the original flange back-cut. After two eligible
process failures, advancing requires confirmed torch OFF, height HOME and a
collision-checked exit along the retained path plus return to the saved station.
The result explicitly marks `process_retry_exhausted`; route completion is not
cut success. The interval stays unresolved until post-batch inspection. Other
faults, cancellation and stale feedback retain normal containment.

## Diagnostics

InspectCut pins its embedded OpenCV binding before importing inference. On the
Jetson this selects `/usr/lib/python3.10/dist-packages/cv2` (OpenCV 4.8), not the
Ubuntu 4.5 binding in the generic Python directory. `kerf_opencv_python_path` can
explicitly select the directory containing `cv2`; empty uses the version-specific
system directory when present. This affects InspectCut only.

Startup checks C++ header/runtime versions, Python major/minor compatibility and
the loaded binding path before invoking native image routines. It also checks
overlay line clipping, logging `[KERF OPENCV] ... overlay_clip_check=passed`.
An incompatible or already-cached binding is a clear startup error rather than
a first-frame segmentation fault. Tests exercise full-size frames with image
subscribers, not only result generation without overlays.

- `/kerf_identification/result`: typed P/G/S, coverage, RGB/depth support and lineage.
- `/inspect_cut_server/diagnostics/pixel_overlay/compressed` and
  `/kerf_identification/pixel_overlay/compressed`: current-feature overlay.
- `/inspect_cut_server/diagnostics/bins`: P/G/S labels and verdict colours.
- `/kerf_identification/strip/compressed`: flattened search ribbon.
- `/kerf_identification/camera_info`: calibration for the RGB image grid.
- `/inspect_cut_server/observations`: optional large raw-frame recording output;
  no longer an inference input in production.

Terminal verbosity defaults to summaries. `[KERF INFERENCE COMPLETE]` names the
exposure, local processing time, frame count and result. `[KERF TRACE GATES]`
reports localization availability and thresholds. `[KERF LOCAL RESULT]` reports
evidence completeness; `[KERF RETURN]` identifies a station hold for recutting.
Per-bin data remain in result messages and reports/TSVs. Verbosity 2/3 opts into
detailed geometric terminal dumps.

`[KERF RESULT]` and `[KERF RETURN]` include merged
`recut_candidates={feature[s0=...,s1=...]; ...}` in original feature coordinates.
These are inspection decisions; they do not indicate that the BT has received
the result or that a recut has been approved. Malformed or mismatched evidence
is still rejected, and all existing motion authorization checks remain.

The action reply contains the authoritative evidence and completion metadata.
Its `kerf_cloud` and `laser_profiles` fields are empty: their full content remains
on `/inspect_cut_server/kerf_cloud` and `/inspect_cut_server/laser_profile`.
This avoids duplicating multi-megabyte diagnostics in the action result RPC.
`[KERF ACTION RESULT SEND]` logs payload size and candidates before the terminal
call, and `SENT` logs when that call returns. The BT separately logs `RECEIVED`
from its action callback, `CONSUMED` on its tick thread, then `[KERF VERDICT]` and
`[KERF RESIDUAL]`. A server completion log alone does not prove BT receipt.
An accepted action still waiting for a result logs once per minute; action
deadlines, watchdogs, QoS, P/G thresholds and recut approvals are unchanged.
# Unassessed endpoint disposition

`endpoint_unknown_max_m` (default 0.004, zero disables) permits a short,
contiguous UNKNOWN prefix/suffix to be omitted from automatic recut candidates
only when it is unlocated in RGB-D and immediately adjoins a located KERF bin.
The process history, laser sweep and minimum image count must be complete.
Measured NO_SUPPORT and interior UNKNOWN intervals still require recutting;
an entirely unobserved or unsuccessful cut cannot disappear through this rule.

Excluded bins retain UNKNOWN, original P/G values and grey visualization. Their
reason is `endpoint_unassessed_excluded`, and logs separately report
`unassessed_endpoints_s`. A fully supported assessed region is labelled
`KERF_ENDPOINTS_UNASSESSED`; this is an experimental workflow disposition, not
evidence of an observed material edge, absence of an edge bridge or separation.
InspectCut and the BT use the same evaluator, so both must be rebuilt for a
policy update. The ROS message layout is unchanged.

# Flange entry and lead-out

Launch defaults: `flange_lead_in_m=0.008`, `flange_back_cut_m=0.008`,
`flange_retry_extra_inboard_m=0.001`, `flange_lead_out_m=0.003`.
The lead-out can be disabled with zero. Web paths have neither this extension
nor the flange entry sequence.

After the forward flange traverse, a checked Cartesian continuation keeps its
endpoint orientation and extends in the selected cutting direction. It is
shown with its torch-OFF return in the approval preview. After torch shutdown
and height HOME, the arm returns to the exact saved endpoint before following
the unchanged retract/transit. Retained residuals ending inside the original
feature do not receive a tail; boundary residuals do, in their travel direction.

Fresh corroborated arc loss is handled locally only during the explicitly
armed back-cut or terminal tail. Tail loss stops motion/output and allows the
checked return after the existing shutdown/reset/HOME sequence. It never
reignites, and does not certify edge clearance. Forward-cut faults, stale IO,
session changes, cancellation and other faults keep their ordinary stop path.
The existing loss grace, watchdogs, approval and collision checks remain.



## Retrospective evidence and repeated measurements (2026-12-13)

Raw `KerfProcessHistory` is retained unchanged. Inference maps each valid IO
sample to measured FK at the source joint timestamps, including a pose rejected
only for delivery age. It interpolates between bracketing poses, never
extrapolates or substitutes a commanded trajectory. OFF/recovery motion and
state transitions cannot bridge process coverage. Unbracketed data stays missing.
The analog-only centered median filters isolated spikes inside one unchanged
process episode; it never filters output, arc transfer, or live height control.

Parameters in `kerf_identification.yaml`:
- `process.retrospective_mapping: true` (false restores strict legacy mapping)
- `process.max_pose_bracket_s: 0.5`
- `process.max_delivery_lag_s: 2.0`
- `voltage.median_window_s: 0.3` (0 disables filtering)
- `laser.accumulate_scans: true`
- `laser.min_assessed_readings: 5`

Laser consensus still requires the configured three positive readings and 0.6
positive fraction; both positive and no-edge readings count toward the five
assessed readings. Invalid sensor returns do not count. Valid completed sweeps
accumulate only for matching cut, geometry, pose, local context, feature, and
exact spatial cell bounds. Repeated publications replace, not add votes. A later
cut invalidates older laser counts only in its attempted intervals. A new
workpiece or welding operation needs a new cut/geometry identity; the software
cannot infer an unreported physical modification. The cache lasts for the
InspectCut process lifetime, not across server restarts.

InspectCut parameter `laser_line.max_measurement_passes` defaults to 2 (range
1–3). The approval and preview include this bounded maximum of the same validated
station/sweep/return route. Repeat only when actionable UNKNOWN bins lack gap
coverage; qualified NO_SUPPORT does not trigger another pass. Within one action,
raw cell values/counts accumulate, retaining exact medians. Across completed
inspections, the inferred diagnostic width is a count-weighted aggregate of
per-sweep medians, not a reconstructed raw median.

If bounded acquisition still leaves actionable UNKNOWN bins because measured
P/G coverage is missing, hold at the saved station and report ACQUISITION_FAILED
with `measurement_intervals`. Completed registered laser counts are retained for
a later inspection; no recut is dispatched from missing data. Measured negative
bins remain recut candidates once measurement completes. Existing endpoint
exceptions remain in force. Cancellations/motion or registration failures do not
retain their incomplete scan as valid. Approval and live watchdogs are unchanged.
Neither process nor gap support establishes through-thickness separation.


## Measured flange re-entry join (2026-12-13)

The configured first entry and forward-only re-entry leave a small interval
without a torch-on centreline traverse. A pierce may remove that material, but
the process model does not infer a pierce footprint or invent voltage coverage.
When the current complete full-flange history contains a measured backward leg,
an OFF connection, and the completed forward retry near the configured entry
positions, its measured join bounds may use fully qualified laser G=1 to resolve
missing P. Partial recuts, webs, incomplete histories and nominal-only recipes do
not qualify. Observed entry endpoints must be within 0.5 mm of their configured
positions; a join never extrapolates onto the rest of the feature.

InspectCut receives `flange_retry_extra_inboard_m` from the same launch argument
as CutProfile. Zero disables the join exception. The original `flange_lead_in_m`
continues to define the edge regions. Joined bins retain measured P and coverage;
only their decision uses S=G while P is incomplete. Fully measured bad P, sparse
G, and measured no-gap G retain normal scoring. Ordinary middle gaps are unchanged.

Exact measured bounds are encoded as `;reentry_join_v1:s0:s1` in the existing
support-policy metadata. Python inference and the native BT evaluator both split
at these boundaries and validate the same scoring rule. No message schema changes.
`KERF REENTRY JOIN` logs the recipe match, and `KERF REENTRY JOIN ACCEPTED` lists
the accepted intervals. Marker/overlay labels show `JOIN:G`. This is operational
kerf support, not through-thickness verification. Live watchdogs, voltage limits,
motion approval and all motion trajectories are unchanged.


### Measured re-entry join across partial recuts

The measured full-flange back-cut/OFF/forward re-entry join remains eligible on
later inspections after unrelated partial recuts. Its provenance is recovered
from retained process history, not from a cached green score. The current
completed history must refer to the same cut, feature, geometry and pose epoch,
frame, and numerically identical corrected feature geometry. Any later dispatched
cut overlapping the join, or an unknown dispatched interval, invalidates reuse.
History remains bounded by the existing retention limit.

Current gap evidence must independently pass the existing join rule. Fresh
negative gap evidence overrides cached positive support. Missing process support
is still reported as missing; it is not replaced by invented voltage evidence.
`KERF REENTRY JOIN` logs the source and current plan/execution, whether provenance
was retained, and the eligibility reason. Voltage filtering, thresholds,
watchdogs, motion and recut approval are unchanged.
