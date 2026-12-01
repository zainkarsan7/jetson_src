# Inspection station routes and freshness

## Trace on 2026-12-01

The captured `/inspect_cut_server/display_planned_path` contained a 279-point,
30.536-second outbound trajectory and a 2,473-point, 271.885-second return.
The return accumulated 77.959 rad across all joints, including 25.464 rad of
wrist-3 travel. Its wrist-3 endpoint change was only 0.371 rad. These are planned
trajectories, not a measurement of executed motion. The operator subsequently
canceled the task and the BT reported `CANCELED_SAFE`.

This run had `relocalize_cut=false` in both the BT and cut server. Recovery
returned to `inspection_home`; the next `InspectKerf` action generated a new
station. That explains the next trip, but does not justify its looping route.

Three implementation issues allowed it:

1. Cut endpoints were IK seeds, not hard constraints on the resulting station.
   The seed publisher also included discarded cut branches before the selected
   branch was known.
2. The return was independently planned. Transit scoring penalized excessive
   travel but still accepted the least expensive successful plan when all other
   attempts failed, however large its travel.
3. Shared station planning required proximity to both cut endpoints separately.
   A valid approach/retract pair could therefore exclude its own endpoints.

## Revised behavior

After cut planning, selected approach/retract pairs replace discarded seed
branches for successfully planned features. Raw hints remain for features with
no selected plan. These messages authorize no motion.

For a single inspection station, InspectCut first tests the actual camera view
at the current pose (including a retry still at its station), then at established
endpoint and midpoint joint configurations. Each candidate must
pass joint limits, collision and camera framing checks. Bounded IK alternatives
are also retained when the candidate quota permits. Candidates stay within an
unwrapped per-joint envelope around the cut endpoints. The same rule is used by
the shared relocalization station planner. A midpoint is a candidate, not an
assumed safe route or an assumed visible camera pose.

For a single-station inspection beginning at home, the return reuses the checked
outbound route in reverse. If a relocalized station and its checked home route
are supplied, the home-to-station leg likewise uses that route in reverse.
When already at the stored station, the route contains a hold rather than a
new station motion. Other starting configurations still require a connector.

Reversal preserves positions, reverses time and velocity, and preserves
acceleration. It requires stopped boundaries and valid trajectory data. Reused
paths are checked against the current scene, actual start, supervision and
approval before motion. No old approval is reused.

The transit portfolio now supports an optional application route validator.
Inspection rejects any candidate whose cumulative travel on any joint exceeds
its direct unwrapped endpoint change by more than the configured allowance.
The check applies before portfolio selection, including guided PTP, so another
planner/candidate can still succeed. Shared station connectors use an excess
allowance of twice `relocalization.station_joint_radius_rad`.

InspectCut parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `view_cut_joint_radius_rad` | 1.0 | Allowed per-joint excursion outside the selected cut endpoint envelope |
| `inspection_max_excess_joint_travel_rad` | 3.141592653589793 | Maximum cumulative detour beyond the direct change on each joint |

A station cannot be guaranteed solely because cutting poses exist: the camera
must actually see the selected feature and have a collision-free route. Rejections
retain their specific predicate; they must not be replaced with unchecked motion.

## Freshness

The deployed InspectCut uses its isolated platform supervision monitor, not a
TaskState or torch-status acquisition watchdog. The BT still checks TaskState
before dispatch. The revision makes retryable heartbeat admission failures for
`InspectKerf` and `RelocalizeCut` a cancellable wait, instead of giving up after
five seconds and requesting containment without having dispatched an action.
Known invalid geometry, process/motion faults and live motion watchdogs retain
their existing behavior. Action transport/result deadlines begin at dispatch.

A clean 45-second observer trace while inspection was awaiting approval measured a maximum TaskState callback gap of
79.7 ms and platform gap of 86.1 ms. It did not reproduce the historical multi-
second gaps during acquisition/processing. Producer diagnostics reported a lifetime maximum combined publish
duration of 321.6 ms and mutex wait of 1.14 ms. This identifies publishing/scheduling
as an investigation area, not proof of a particular DDS or CPU root cause.
Early observer runs that scanned `/proc` inside the subscriber executor are
excluded from gap conclusions because the observer itself delayed callbacks.

## Preview and diagnostics

Use `/inspect_cut_server/display_planned_path` for the complete kerf route and
`/cut_profile/batch_preview` for the full original cutting batch. The shared
`/display_planned_path` has several publishers and can show a different server's
most recent or retained trajectory.

Relevant messages include `[CUT INSPECTION SEEDS]`, `[KERF EXISTING STATIONS]`,
`[KERF SWEEP]`, `[CUT STATION CANDIDATE]`, `[KERF ROUTE REUSE]`,
`[KERF TRANSIT REJECT]`, `[CUT STATION TRANSIT REJECT]`, and
`[GOAL ADMISSION WAIT]`.

The trace, captured trajectory, numerical analysis and patch are under
`diagnostics/inspection_failures_20261201` in this workspace. Local and Jetson
build/test results and the deployment manifest are recorded there.

The profile configuration is explicitly constrained to `IPN_160` for the known
stock in this run, at the operator's request. Set `expected_profile: ""` to
restore automatic identification for unknown stock. This constrains the model
identity; it does not guarantee an accurate pose fit from incomplete observations.
