# Torch axis placement and kerf overlay

The selected torch orientation is retained. For a desired point `p` on the
feature surface, outward unit normal `n`, outward torch axis `a = R_tcp * Z`,
and normal clearance `d`, the commanded TCP is:

```
p_tcp = p + d * a / dot(n, a)
```

Search extends along `-a`. The formula preserves normal standoff and places
the modeled axis intersection on `p`. It is applied before IK and collision
checking to geometric candidates, orientation repair, and all process poses.
Approach/retract use their larger normal clearances. The process generator
keeps one orientation along its straight cut. Rigid relocalization transforms
both geometry and the compensated trajectory, preserving the construction.
Recuts use their existing sliced geometry; web trimming is unchanged.

The final graph validator maps FK poses back to equivalent normal-offset
points and checks the existing endpoint, line, and orientation tolerances.
Tilt limits, collision checks, approvals, watchdogs, and verdicts are unchanged.

During execution admission to each feature, `/cut_profile/axis_trajectory`
publishes `hb_robot_interfaces/msg/CutAxisTrajectory` for the stored cut-only trajectory.
It includes the adjusted plan ID, feature ID, execution/version identities and
the configured TCP link. It describes a commanded
path, not achieved motion or confirmed arc transfer. The inspection server
matches the goal's source plan and feature, checks the frame and joint set,
and computes bounded diagnostic FK. Missing metadata is labeled unavailable;
the normal feature direction is never substituted for the actual planned axis.

In `/inspect_cut_server/diagnostics/pixel_overlay/compressed`:

- Amber dashed: nominal feature.
- Cyan: corrected feature and slit edges.
- White dotted: last attempted interval.
- Green: executable torch-axis intersection with the corrected model surface.
- Grey: executable calibrated TCP path and endpoint axis-to-surface lines.

The TSV/report contains `EDGE kind=axis_hit`, `planned_tcp`, and `axis_ray`,
world/pixel endpoints, normalized feature coordinates, and signed normal
clearance in metres. Add `/cut_profile/axis_trajectory` to diagnostic recordings
to retain the executable geometry. The image remains self-contained.

These intersections use the model surface; they do not establish the true
surface position, torch height, arc path, or cut-through. Residual camera/model
alignment errors remain a separate measurement problem.
