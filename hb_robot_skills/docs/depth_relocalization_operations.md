# Depth relocalization and admission retry

Restart skills and the BT after building; running servers retain the old code
and server-owned plans. Do not restart a server during motion. A new skills
instance requires fresh planning.

`config/cut_relocalization.yaml` now defaults `relocalization.depth_only: true`.
The local fit estimates one signed displacement along the selected feature's
nominal outward normal. It preserves orientation and tangential coordinates;
the IMU attitude prior is not applied in this mode. It cannot repair incorrect
profile dimensions, endpoints or a significant surface-angle error. Point-count,
surface coverage, residual and displacement checks still apply. False restores
the previous bounded ICP mode, including its optional attitude prior.

`[CUT LOCAL DEPTH]` records signed offset, retained points, final RMS and surface
coverage. `[CUT LOCAL FIT]` reports one observable degree of freedom in depth
mode. Existing reference, observed, fit and aligned cloud topics remain available.
The correction and collision snapshot remain private to the selected feature.

NBV now uses a first-hit test against the profile section, a configurable
camera-body frustum, remaining support and novelty relative to previous views.
It models a prismatic, straight-edged section, not environmental occluders.
The camera-body convention is +X forward, +Y left, +Z up. The default frustum is
80 by 60 degrees; set it to the usable cropped camera field of view. Minimum
view separation is 15 degrees; orbit and joint/home travel bounds are unchanged.
`nbv.min_information_gain` is enforced. A low-gain/reachability stop still returns
the best usable profile, with its ambiguity reported.

Shared station planning tries camera roll from the solved cut entry and retract
postures before home roll. It first checks the actual joint midpoint between
approach and retract, followed by the endpoints and quarter points. These are
candidates, not assumed-safe paths: joint limits, collision, camera visibility
and connecting trajectories must all pass. If needed, IK tries aiming from the
midpoint camera position, the nominal station and bounded oblique views.
`station_position_tolerance_m` (0.05), `station_view_tilt_rad` (0.35),
`station_samples` (16) and `station_ik_timeout_s` (0.05) configure this search.
The joint radius still applies relative to both cut endpoints; sampled solutions
are not capped before that check. `[CUT STATION CANDIDATE]`, `[CUT STATION IK]`,
`[CUT STATION ROUTE]` and `[CUT STATION EXHAUSTED]` distinguish geometric, IK,
visibility, joint-envelope and connector failures. Long home routes reuse the validated nominal cut
transits, joined at stopped, continuous boundaries to newly planned local
connectors. The combined routes are collision-checked again. Logs identify IK,
visibility, joint-bound and connector failures; an invalid station never silently
disables requested relocalization.

Station planning reuses CameraInfo from the persistent receiver's latest valid
observation. Calibration does not need a newly captured image for each feature.
If the receiver has never obtained valid calibration, it keeps waiting in short,
cancelable acquisition calls. `[CUT STATION WAIT]` and `[CUT STATION CALIBRATION]`
distinguish that startup wait from retained-calibration reuse. Only the fixed
camera-link-to-optical-frame transform uses latest TF; measurements still use
the world-to-camera transform belonging to each fresh observation.

`relocalization.capture_timeout_s: 0.0` now defaults to the InspectProfile pattern:
retry individual camera timeouts until `capture_frames` fresh observations have
been integrated. `[CUT LOCAL SAMPLE]` reports progress. Cancellation, platform
stability, station-pose and fit-quality checks remain active. A positive timeout
explicitly restores bounded acquisition with the existing minimum-frame rules.
InspectProfile itself is unchanged.

## Preview displays

Keep the normal trajectory display on `/display_planned_path` for the active
approval. Add another MoveIt Trajectory display named `Cut batch overview`, topic
`/cut_profile/batch_preview`, for the complete nominal batch including station
visits. Publishing the next approval never overwrites this overview. Toggle the
overview on for review and off to focus on the active approval. The batch overview
is planning context, not authorization for later locally adjusted cuts.
Both publishers retain the latest message; create displays before planning if
the installed MoveIt display uses volatile subscriptions.

The cyan `cut_segments` line on `/cut_profile/cut_plan` is the nominal requested
interval, including standoff, before local depth correction. Relocalization
updates the approval trajectory, not this marker. Inspection viewpoints and
depth-profile bins are observations, not the selected repair command.

The BT logs `[KERF VERDICT]` and `[KERF RESIDUAL]` after validation, then
`[RECUT SELECT]`, `[RECUT PLANNED]`, `[RECUT DISPATCH]` and `[RECUT RESULT]` as a
repair progresses. `s0` and `s1` are normalized along the original feature, not
the previous repair: 0 is its defined start, 1 its defined end. Web coordinates
include the original end-clearance trimming. These messages are recorded by
bagging `/rosout`; there is currently no dedicated selected-interval topic.

Previously attempted or cut intervals remain eligible for a newly planned recut
supported by current evidence. `[RECUT PERMISSION]` reports the overlap count and
retained history; overlap no longer vetoes BT selection, server planning or
server execution. Selection prefers less-attempted intervals without filling gaps
between them. The old hard-coded four-recut cap is removed. Each fresh plan still
goes through the configured localization, motion approval and live checks; an
already consumed plan ID is not replayed. Attempt counts and interrupted/successful
results remain in the ledger and logs. Inspection still has its separate existing
attempt limit.

## Task admission and recovery

BT launch arguments `task_state_timeout_ms:=1500` and
`goal_admission_wait_s:=5.0` separate TaskState freshness from the unchanged
750 ms platform admission limit. Height/torch watchdogs and motion-server
authorization are unchanged. Header age is still included; old messages are
not made fresh by receiving them late.

Before InspectKerf or RelocalizeCut is dispatched, transient authorization loss
waits for fresh data for up to five seconds. No goal is sent, no inspection
attempt consumed and no original feature re-executed during that wait. Explicit
pose invalidation, faults and identity mismatches still reject the request.
`[GOAL ADMISSION WAIT]` and rejection messages name the predicate and report
source age, callback age/gap, task/platform limits and rejected-message counts.

If that bounded wait expires, containment is confirmed once and the checkpoint
is PAUSED. Restore live authorization and use `/task_session/resume`; it retries
the same pending inspection or localization. Actual interrupted robot motion
continues to require `/task_session/recover`. Actual inspection failure still
uses `/task_session/inspect`. Deferral preserves the old feature's
unverified ledger but clears the global execution-uncertainty latch after
containment, allowing another uncut feature to proceed.

For timing diagnosis, record `/task_state_server/timing` and
`/bt_executor/task_state_timing` with `/task_state`, `/platform_supervision` and
`/rosout`. Producer timer/publish delays and consumer callback/lock delays are
different measurements. Source age includes transport, scheduling and clock
offset; it is not a standalone DDS-latency measurement. Maximum gaps are lifetime
maxima and do not prove the cause of a later rejection.
