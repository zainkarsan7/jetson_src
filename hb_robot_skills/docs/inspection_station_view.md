# Inspection station viewing policy

The station remains the saved per-feature relocalization, recovery and kerf
inspection checkpoint. Its exact joints and checked connectors are retained;
this change does not alter approvals, watchdogs, cutting or recovery semantics.

Station search uses the calibrated RGB **optical +Z** viewing direction, including
the fixed `camera_visor` to optical transform. Optical roll about +Z can span a
full turn. This is not an Euler yaw/roll allowance in the housing/tool frame.

Defaults:

| Setting | Relocalization station | Standalone InspectCut |
|---|---|---|
| Position search radius, 0.12 m | `relocalization.station_position_tolerance_m` | `view_position_tolerance_m` |
| Maximum off-normal angle, 15 degrees | `relocalization.station_view_tilt_rad` | `view_front_angle_rad` |
| Optical roll, +/-pi | full range | `view_roll_tolerance_rad` |
| Additional candidates per branch, 48 | `relocalization.station_samples` | `view_samples` |

Both node parameter blocks live in `config/cut_relocalization.yaml`, loaded by
`skills.launch.py`. The cut joint envelope, IK consistency, route validation,
speed settings and approval requirements are unchanged.

Search first checks the existing unwrapped joint midpoint, approach and retract.
They must pass the same view checks as IK candidates. Next, the camera is
oriented along the feature's inward normal, preserving seed image roll, and
sampled near the midpoint/endpoint camera positions and normal standoff poses.
A finite deterministic pattern tests optical rolls, farther/nearer standoffs
and lateral offsets. Bounded direction alternatives remain inside the angle
limit. No result is silently accepted with an oblique or clipped view.

The optical axis **and the ray from feature centre to camera** must be within
15 degrees of the appropriate surface normal. Reorienting a camera at a grazing
position alone therefore cannot satisfy the gate. The complete physical feature
(including original endpoints, even for a recut) is projected with the raw RGB
distortion model: seven positions along the feature, extended 5 mm at each end,
and three positions across a +/-10 mm axial band. All 21 points must be within
the image with an eight-pixel border and inside the acquisition depth range.
This is a framing check, not proof that every pixel contains a visible kerf or
that a cut went through; self-occlusion and real geometry can still affect evidence.

`CUT STATION POLICY` reports the active settings. `CUT STATION CANDIDATE` reports
axis/incidence angles, framed samples, image margin and the failed predicate.
`KERF VIEW POLICY` / `KERF VIEW REJECT` expose the same checks for independent
post-cut station planning. Examples include `optical_axis_not_front_facing`,
`feature_view_too_oblique`, `full_feature_outside_image` and
`feature_outside_depth_range`. Station planning can still fail if no candidate
meets visibility, reachability and collision constraints together.

InspectProfile and kerf verdict thresholds are not changed. The new sampling
pattern is opt-in to avoid changing unrelated exploration callers.
