# Relocalization computation and motion checks

Station admission, approval and physical transit require the existing fresh
TaskState authorization, unchanged baseline, torch OFF and height HOME. The
active-motion timer uses the same predicates and reports the exact failed ones.

After station motion and stationary confirmation, RGB-D capture, conversion,
cropping, ICP and adaptation planning do not require TaskState, torch IO or
height heartbeat freshness. They retain explicit cancellation, stop-generation
and escape checks, known scene/pose invalidation and baseline identity checks.
Relocalization now receives `/platform_supervision` on its own node, ROS context,
middleware participant and executor thread (`cut_profile_server_relocalization_platform`).
The receiver does not process clouds, publish previews or wait for services.
The existing motion/height/torch watchdogs and their limits are unchanged.

After robot stop confirmation, stationary processing waits cancelably for fresh,
STABLE, authorized and IMU-stable supervision. A missing heartbeat (750 ms receive
limit) or temporary loss of supervision holds the action at the existing station.
It does not command a return home or automatically start containment. Once
supervision returns, acquisition starts a new frame batch with a new timestamp
boundary. No points or depth/ICP result from the interrupted batch are reused.
The default frame-count acquisition has no overall time limit; an explicitly
configured positive capture timeout still applies separately to each attempt.

The receiver retains a continuity epoch, so a gap or uncertain message during
expensive processing remains visible even if STABLE messages return before the
worker next checks. A gap during adaptation or preview publication also discards
that attempt; the original parent is not superseded until the final check passes.

Reported hard motion, or a valid MPU channel reporting instability, latches a
movement epoch. Movement after the stationary session begins invalidates the
measurement and fails the action through normal recovery handling. A later STABLE
message cannot clear that event within the same action. Missing/invalid IMU samples
alone are treated as missing supervision, not evidence of movement. Existing pose
invalidation, scene identity and version checks remain authoritative. No global
scene or TaskState is modified by this receiver.

Cancellation is checked during the 50 ms wait loop. Depth/ICP quality, coverage,
correction bounds and station-pose checks still apply. Fresh motion admission and
operator approval are still required before any adjusted cut can execute.

Successful computation only stores a private adjusted plan. ExecuteCut still
requires its normal approval and fresh motion/process admission checks.

Look for `[RELOCALIZE PLATFORM WAIT]`, `[RELOCALIZE PLATFORM RESUMED]`,
`[RELOCALIZE REACQUIRE]` and `[RELOCALIZE MEASUREMENT INVALIDATED]` in `/rosout`.
They distinguish waiting/restarting from actual movement. Receive age, callback
gap, callback count and continuity/movement epochs are included. This age measures
local callback reception; it does not measure end-to-end DDS latency.

Look for `[RELOCALIZE GUARD FAILED] stage=... predicate=...` in `/rosout` and
the action result. Platform failures include the checked message age, limit,
state and stability flags. Motion failures list the failed predicates and task
and height ages. The first worker-side guard failure is retained in the result;
the active-motion timer logs its triggering snapshot before requesting stop.

Rebuild `hb_robot_skills` and restart the skills process to load the new code.
Rebuilding does not change a running server. Stored plans belong to that server
instance and must be planned again after restarting it. This revision adds no
interfaces or BT XML requirements, and preserves the normal recovery bookkeeping.
