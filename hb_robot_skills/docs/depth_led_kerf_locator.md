# Depth-led kerf location

`config/kerf_identification.yaml` selects `surface.trace_strategy: depth`.
Set it to `rgb` to reproduce the previous contrast-led locator. This changes
trace location, not the operational P/G decision or recut approval policy.

The locator uses the existing aligned RGB-D exposure, its camera calibration,
exposure-time transform and corrected feature geometry. Native depth pixels
are assigned to a ribbon about the projected cut. Signed distance from the
modeled face is compared with a local baseline between two surface lips;
a uniform face offset or slope is not a kerf. Recess candidates must have
measured support on both sides and in their interior. A bounded missing-depth
corridor can locate a candidate, but is explicitly not a measured recess.
Neither establishes through-thickness separation.

The bounded search favors a continuous nearby trace. Brightness/contrast is
reported at that location but cannot veto a depth candidate. The existing
minimum three usable frames and 0.6 frame-support fraction remain; locations
must agree within `surface.depth_temporal_tolerance_mm` (2 mm). The search
does not add endpoint extrapolation, extend the cut, or infer material edges.
Multiple adjacent kerfs can still be ambiguous.

Diagnostics:

- `/inspect_cut_server/diagnostics/pixel_overlay/compressed`: current feature,
  projected cut and observed trace, colored by the existing P/G verdict.
- `/inspect_cut_server/diagnostics/depth_residual/compressed`: rectified ribbon
  about the current feature, signed face distance clipped to -10..+10 mm;
  white means missing depth, cyan is the projection, green is a measured recess
  candidate, orange is a bounded missing corridor. This is a rectified strip,
  not a camera image requiring CameraInfo.
- `/kerf_identification/result`: classification `DEPTH_TRACE` (4) or
  `DEPTH_EDGE_CANDIDATE` (5), `trace_located` and `trace_offset_m`.
  Existing RGB support fields retain their literal RGB meaning. P/G/S fields
  retain their existing meaning and thresholds.
- `[KERF TRACE GATES]`: locator, frame count, located bins and classification
  counts; detailed per-bin evidence remains in messages/TSV, not INFO spam.

Images are subscriber-gated. Inference remains synchronous inside InspectCut;
there is no new action, service, subscription or acknowledgement handoff.

## Laser station allowance

The saved failing 220 mm left-web sweep was replayed through read-only IK/FK
and state-validity queries. All 55 sampled states passed in the current scene;
the maximum station delta was 1.01167 rad and adjacent step 0.00653 rad.
The YAML station allowance is now 1.05 rad. This replay did not execute motion
or validate the complete entry/return trajectory. Production still checks
both scenes, interpolated states, complete transits, the 0.15 rad adjacent
limit, approval and motion watchdogs.

Rejection logs distinguish the closest solution's station/adjacent excess from
unrelated far IK branches. `validated_waypoints_best` counts accepted points;
`furthest_waypoint` can name the rejected target. `KERF LASER IK COMPLETE`
reports peak travel and explicitly says transit validation is still pending.
