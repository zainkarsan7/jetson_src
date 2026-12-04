# Depth relocalization and admission retry

Restart skills and the BT after building; running servers retain the old code
and server-owned plans. Do not restart a server during motion. A new skills
instance requires fresh planning.

`relocalization.correction_mode` replaces the old `relocalization.depth_only`
boolean. Select it in `config/cut_relocalization.yaml`, or override it for one
skills launch with `relocalization_correction_mode:=0`, `:=1`, or `:=2`:

| Mode | Fit | Rotation / attitude prior |
| --- | --- | --- |
| 0 | One signed displacement along the selected surface normal | Rotation locked; prior disabled |
| 1 (current YAML default) | Observable XYZ translation from point-to-plane ICP | Rotation locked; prior disabled |
| 2 | Observable translation and rotation from point-to-plane ICP | Optional attitude prior enabled |

Mode 1 solves the constrained three-variable translation equations directly;
it does not fit a six-variable transform and discard its rotation afterwards.
A single plane constrains only its normal displacement, so tangential shifts
remain zero unless the captured normals constrain them. Rank 1/3 or 2/3 is
reported and accepted if the existing correspondence, RMS, overlap and magnitude
checks pass; full-pose mode retains its minimum rank of 3/6. The fit does not
align arbitrary crop centroids to invent missing lateral information.

Mode 2 selects the existing bounded translation/rotation fit on the selected
feature. The limits are 50 mm
displacement at the workpiece reference origin, 0.12 rad (6.9 degrees) total
axis-angle rotation and 30 mm correspondence distance. Final RMS remains limited
to 4 mm. These are acceptance limits, not requested corrections. The optional
fresh attitude prior is enabled; missing attitude does not block acquisition.
Weakly observed directions retain the prior rather than being freely fitted.
An isolated flat face does not reliably determine translation along that face
or rotation about its normal. Observed edges or another face are needed to
constrain those components; larger limits cannot supply missing geometry.

Set `relocalization.correction_mode: 0` to estimate only one signed displacement
along the selected feature's nominal outward normal. This preserves orientation
and tangential coordinates and disables the attitude prior. None of the modes changes
the profile dimensions or models a bowed beam. Point-count, coverage and residual
checks still apply. Parameters are read when the relocalizer is constructed;
changing the YAML requires a skills restart and fresh plans, not merely a live
`ros2 param set`. The global workpiece scene remains unchanged, and adapted cut
trajectories still require validation and approval.

On 2026-12-01 an offline NumPy counterpart of the ICP calculation was replayed
on a retained bottom-flange snapshot (251 reference samples, 3,885 fit samples).
Point-to-plane RMS was 0.918 mm for the current depth-only alignment and 0.513 mm
after ICP, with 3.642 degrees rotation and 4.495 mm origin displacement. Both
had 100% correspondence support at the 30 mm cutoff. This replay used an identity
prior, reached the 30-iteration limit and is diagnostic evidence, not production
solver equivalence, a validated trajectory or proof of edge alignment. It
supports unlocking rotation within the existing limits, not increasing them.

`[CUT LOCAL DEPTH]` records signed offset, retained points, final RMS and surface
coverage. `[CUT LOCAL FIT]` reports one observable degree of freedom in depth
mode. Existing reference, observed, fit and aligned cloud topics remain available.
The correction and collision snapshot remain private to the selected feature.

For translation-only cutting, restart skills with:

```bash
ros2 launch hb_robot_bringup skills.launch.py relocalize_cut:=true relocalization_correction_mode:=1
```

The BT still only needs `relocalize_cut:=true`; it consumes the server's corrected
context without changing its action or recovery protocol. `[RELOCALIZE MODE]`
prints the selected mode at construction. `[CUT LOCAL FIT]` and the retained
`/cut_profile/relocalization/status` report the mode, XYZ correction in the
planning frame, rotation and observable rank. The old boolean is ignored with
a warning if still present. Parameters are startup settings; use fresh plans
after changing modes.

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
interval, including standoff, before local correction. It remains available for
comparison and is not the relocalized path.

Add an RViz **MarkerArray** display on `/cut_profile/relocalized_plan`. Select
Reliable reliability and Transient Local durability so a late-added display
receives the retained overlay. Orange is the adapted cutting path, blue is
approach and violet is retract. These polylines come from forward kinematics of
every waypoint in the actual adapted trajectories, not from transforming the
nominal marker. Labels show the feature, local plan/context IDs, CUT START/END,
and normalized repair intervals when the stored plan contains them. This is
the planned robot TCP, including the planned standoff; live height-controller
extension is not represented. It is not a measured kerf or workpiece-surface line.

The overlay is event-driven and retained after execution for debugging. It is
cleared when another relocalization begins or its candidate is discarded or
invalidated. It grants no execution permission. Keep the nominal and relocalized
MarkerArray displays separately switchable to compare their locations.

`/cut_profile/relocalized_preview` retains the corresponding robot trajectory,
including the station connections and return home. Use an optional MoveIt
Trajectory display for this topic. It does not replace `/cut_profile/batch_preview`
or the active approval on `/display_planned_path`. Stopped compatible phases
are joined into one preview timeline; if they cannot be joined, their original
phase trajectories are retained and the reason is logged. Only preview messages
are joined; execution continues to use the original validated phases. Inspection
viewpoints and depth-profile bins are observations, not a selected repair command.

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

## Receiver isolation comparison (2026-12-01)

Height status now belongs to `/cut_profile_server_height_receiver`, with its own
ROS context and executor. Height service requests/replies remain on the cut
server. BT TaskState belongs to `/bt_executor_task_state_receiver`, also with its
own context and executor; action traffic remains on the BT's main context.
Receiver names inherit the owner name and namespace. Both receivers use the
owner's ROS domain and resolved topic name.

This comparison changes neither QoS nor timeout values. Height remains reliable,
volatile, keep-last 1; TaskState remains reliable, transient-local, keep-last 1.
Height timestamps still represent actual callback entry; TaskState still includes
source timestamp age using the BT owner's clock. Invalid samples do not refresh
the state. All motion and authorization checks remain in force.

After rebuilding, restart skills and BT. Startup must show `[HEIGHT RX CONFIG]`
and `[BT TASK RX CONFIG]` with `executor=isolated_context`. Use the same launch
arguments and recording topics as the previous run. Compare BT consumer timing,
producer timing, and height failure diagnostics before considering a QoS change.
Separate reception removes shared executor/context contention; it does not
guarantee deadlines under CPU, network or middleware overload.
