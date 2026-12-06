# IO replies and laser sweep diagnostics

`torch_io_reply_priority` defaults to 10 (Linux FIFO). Only SetIO response
handling runs on this isolated context/executor; the UR control loop retains
its higher priority 50. Startup prints the actual scheduler policy/priority.
An OS permission error is explicit, rather than silently claiming priority was
applied. Set 0 to use normal scheduling. Service QoS, response deadlines,
freshness checks, ACK/feedback requirements and fault latching are unchanged.

Containment's repeated asynchronous OFF requests and its synchronous OFF
handshake share a pending request. Logs show `coalesced=1` and the same operation
and request ID. A timed-out waiter still fails; fresh OFF feedback cannot turn
a missing ACK into success. An ON request cannot overtake an outstanding OFF.
This removes client executor contention and OFF request bursts; it does not
guarantee that the controller, network or hardware always replies on time.

Laser planning tries the nominal distance and normal incidence first. It also
uses incidence angles inside the existing `laser_line.max_axis_angle_rad`,
with a 1% margin. Rotation is about the laser line, which stays perpendicular
to the kerf; sensor position is adjusted to keep its axis intersection on the
same feature coordinate. Equivalent joint angles are unwrapped toward the
seed only within URDF limits. The same station/adjacent travel and collision
checks apply. Out-of-bound IK branches are rejected *inside* the IK search so
the solver can continue looking within its existing per-call budget.

`laser_line.standoff_search_radius_m` is optional and defaults to **0**, keeping
the configured 220 mm clearance. Its maximum is 25 mm. If enabled, each candidate
uses one fixed distance for the entire sweep, and evidence checks use that
approved distance. No sweep is executed without complete validation and approval.

Read the failure as follows:

- `ik_search_no_solution`: solver found no solution in its stated time budget;
  this alone does not prove the pose unreachable. Logs include seed-to-target
  displacement/rotation and explicitly say collision checking was not reached.
- `ik_joint_branch_rejected`: IK produced solutions, but they exceeded joint
  limits, station travel or adjacent-waypoint travel; the offending joint and
  maximum displacement are logged.
- `corrected_scene_collision` / `nominal_scene_collision`: a solved state collides;
  the colliding pair is logged.
- `station_to_laser_start` / `laser_end_to_station`: the Cartesian sweep solved,
  but its connector did not pass the planner/validation chain.

The final summary counts each rejection and reports the furthest waypoint.
`/inspect_cut_server/laser_planning_markers` shows the exact proposed and failed
poses. A valid saved inspection station with an unavailable laser sweep is
reported separately from a failed station route.
