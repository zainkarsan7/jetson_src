# Profile identification and bounded NBV inspection

The inspection policy is in `hb_robot_skills/config/profile_inspection.yaml`, loaded
by `skills.launch.py` for `inspect_profile_server`. Rebuild `hb_robot_perception`,
`hb_robot_skills`, `hb_robot_task_planner` and `hb_robot_bringup`, then restart the
skills and BT launches to load the new policy and goal settings.

## Identifying IPN160 versus IPN180

Inspection returns the best available usable fit within the requested view budget.
The fit and diversity targets terminate exploration early; they do not reject a
result merely because the budget was exhausted before reaching those targets.
A partial web can fit both library sections: a small data-to-boundary residual is
not evidence that the total height and flange width were observed.

The default early-stop targets are:

- Three distinct acquired viewing directions (at least 8 degrees apart).
- RMS below 4 mm, inliers above 0.6, boundary coverage above 0.4.
- A best-versus-runner-up RMS gap of at least 0.75 mm **and** 15% of the runner-up RMS.

These are initial engineering thresholds, not calibrated classification
probabilities. Inspect their values on real captures. Repeated frames or camera
roll at one position do not count as distinct views. The BT currently requests
three views. A smaller view budget is allowed and returns the best available fit;
it simply cannot reach a larger diversity target. With both values set to three,
inspection normally uses all three views. A larger budget permits early stopping.

If the view budget or reachable bounded views are exhausted, the server returns
through the usual approved home motion and commits the last usable fit. The result
and `/profile_inspection/selection` report `mode=best_available`, the reason for
stopping, both fits, their gap and the view count. A successful target-based stop
reports `mode=target_reached`. If a later aggregate cannot be fitted, the last
usable fitted reference is retained; an unfitted update cannot trigger early stop.
No fit at all, invalid geometry, cancellation, failed/rejected motion, platform
instability or a failed TaskState commit still produce failure. No estimate is
fabricated to satisfy the budget policy. The BT accepts a successful committed
result without reapplying its former RMS/inlier/coverage quality thresholds.

If the stock is positively known, set `expected_profile: "IPN_160"` (or
`"IPN_180"`). This constrains the nominal library; it does not estimate the size.
Fit quality and diversity remain early-stop targets. Leave it empty for automatic
identification. Do not use this parameter to disguise an unknown size.

Inspect `/profile_inspection/selection` for both RMS values, the gap, fit quality
and distinct-view count. `/profile_inspection/matches` visualizes the top two
nominal fits. The published ProfileEstimate remains provisional until commit.

## Inspection goal parameters

The four BT goal settings are typed launch arguments and `bt_executor` parameters:

| Launch argument / parameter | Default | Meaning |
|---|---:|---|
| `inspect_profile_max_views` | 3 | Maximum acquired viewpoints |
| `inspect_profile_samples_per_view` | 3 | Accepted RGB-D integrations per viewpoint |
| `inspect_profile_depth_range` | 0.75 | Depth range in metres |
| `inspect_profile_camera_standoff` | 0.4 | NBV camera standoff in metres |

```bash
ros2 launch hb_robot_bringup hb_robot_bt.launch.xml \
  relocalize_cut:=true \
  inspect_profile_max_views:=5 \
  inspect_profile_samples_per_view:=3 \
  inspect_profile_depth_range:=0.75 \
  inspect_profile_camera_standoff:=0.4
```

Values are read at BT startup and logged as `[INSPECTION GOAL]`. Counts must be
positive uint32 values; distances must be finite and positive. The persistent
RGB-D retry loop now collects the requested integration count; previously it
stopped at the first accepted frame even when `samples_per_view` was greater
than one. Intermittent delivery does not exhaust a separate wall-clock capture
deadline. Cancellation and platform stability checks remain in that loop.

## View selection and travel

The reference is the SRDF `inspection_home`, not the latest camera position.
Candidate orbits are 0, ±15 and ±30 degrees by default; the ±60 degree candidates
are removed. Actual IK solutions must remain inside the configured frontal
sector and within 0.35 m of the home camera position.

Default joint bounds are 1.0 rad maximum / 3.0 rad summed travel from the current
view and 1.2 rad maximum / 3.0 rad summed displacement from home. Joint differences
are not wrapped modulo 2π. NBV transits are also checked at every trajectory
waypoint against the home joint/camera envelope, in addition to existing transit
length, collision and approval checks. The existing separately approved return
home planner is retained.

Scoring combines uncovered-boundary gain, angular separation from previous
captures, current joint travel and displacement from home. The motion weight is
0.5 rather than 0.001. This is a bounded heuristic, not a guarantee of observing
every discriminating flange surface. Self-occlusion is not modeled by the gain
heuristic; the real fit and ambiguity checks determine whether to stop early.

The camera pose is a body-link frame: +X forward, +Y left, +Z up. Eigen quaternion
components are assigned to ROS x/y/z/w explicitly. Roll tolerance is now 0.35 rad
rather than π. `inspection_ang_tol` is the canonical parameter; the old
`inspection_ang_tol_` spelling remains a fallback for existing configurations.

## Matching and symmetry

The matcher compares transformed **whole boundaries** before removing a canonical
seed. For the current doubly symmetric IPN line models, eight seeds reduce to
two proper rotations: 0 and 90 degrees. The 90 degree seed is retained because
PCA may interchange the section axes. Asymmetric or arc-containing geometry
does not automatically lose reflected hypotheses. Legacy reflected matches
still convert to a proper 3-D rotation for ROS quaternions and extrusion.

After coarse and fine search, local refinement reduces the old 5 mm / 2 degree
grid error to sub-millimetre steps. This reduces quantization bias between close
nominal models; it cannot repair missing surfaces, registration drift or wrong
beam geometry. Feature relocalization adjusts a local rigid pose and still uses
nominal feature geometry: it cannot generally turn an IPN180 model into IPN160.
The merged observations also rely on the existing camera/robot transforms;
configuration-dependent base deflection can distort that cloud. Bounding travel
reduces the excursion but does not estimate or remove this deformation.

## Verification

Focused tests cover both nominal sizes, quarter-turn/reflection equivalence,
legacy reflected pose serialization, ambiguous partial-web observations,
fixed-home bounds, accumulated joint drift, wrist wrap and repeated-view rejection.
No live motion or section-identification accuracy is certified by these synthetic
tests. Compare the top-two fits and preview the bounded NBV motion on the actual
workpiece before accepting the new estimate.
