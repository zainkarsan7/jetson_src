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

P is spatial process support, G is assessed gap-cell support, and S=min(P,G).
Green means supported kerf, red means assessed insufficient support, and grey
means insufficient observations. With three assessed laser cells, two supporting
a gap and one reporting no edge produce G=2/3, below 0.8: a recut candidate.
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

