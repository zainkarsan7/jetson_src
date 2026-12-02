# Profile registration trial

Keep `expected_profile: IPN_160` in `config/profile_inspection.yaml` for this stock.
The persistent acquisition loop, platform supervision, motion approvals and
best-available-at-view-limit policy are unchanged. Section agreement is an
early-stop target, not a new reason to abort or discard an observation.

## Geometry changes

- Preserve the deployed ICP correction envelope for this trial. Correct the
  squared-distance argument to PCL's fitness calculation. Log overlap, before/
  after RMS, rotation and displacement at the observation centroid. A large
  correction produces a warning without a new tight acceptance threshold.
- Retain 2.5 mm voxels in fusion and workpiece extraction; use 5 mm only for ICP
  search. All sizes are configurable. Camera origins stored with observations
  receive the same ICP correction as their points, for consistent visibility.
- Fit one shared cross-section pose over five 15 mm slices, at offsets
  -60, -30, 0, 30 and 60 mm around the existing cut-plane reference. Each usable
  slice has equal total fitting weight and at most 240 representatives.
- Prefer visible boundary faces and add a soft measured-normal penalty.
  Back-facing/self-occluded faces do not attract points solely because they are
  close. Missing surfaces are not invented. Normal-axis degeneracy is reported
  and uses the spatial PCA axis as a fallback, rather than failing acquisition.
- Refine each slice locally around the shared result to measure disagreement.
  Three slices, <=6 mm shift and <=3 degrees rotation are early-stop targets.
  These metrics are not an absolute accuracy certificate; common bias can affect
  all slices. Known stock identity does not establish its physical pose.

## RViz topics

Use PointCloud2 displays with **Best Effort**, **Transient Local**, queue depth 1
and fixed frame `world` (or the configured scene frame). Topics publish once per
acquisition, not continuously; each diagnostic cloud is capped at 12,000 points.

| Topic | Meaning |
|---|---|
| `/profile_inspection/registration/raw_projection` | Current depth cloud transformed with image-time TF, before filtering or ICP. |
| `/profile_inspection/registration/icp_input` | Filtered, downsampled observation used for ICP. |
| `/profile_inspection/registration/target` | Accumulated reference used by that ICP call; empty for the first sample. |
| `/profile_inspection/registration/registered` | Same observation after the proposed ICP correction. Check `accepted` in the log; a rejected candidate is visualized but not fused. |
| `/profile_inspection/fit_surfaces` | MarkerArray of fitted section boundaries, with point counts, signed mean and RMS error. Gray means no support. |

The existing `/profile_inspection/scene_cloud` remains the fused scene output.
The four registration clouds share the input image timestamp so their updates
can be associated with one `[PROFILE PROJECTION]`/`[PROFILE ICP]` log pair.
Normal fitting metadata is internal; no ROS message definitions changed.

## Logs to compare without recording

- `[PROFILE PROJECTION]`: image stamp, raw count, camera transform, projected
  centroid. This identifies changes before ICP.
- `[PROFILE ICP]`: seed/accepted, before/after RMS and overlap, centroid shift,
  full correction transform and processing time. `inf` RMS for the seed means
  there was no reference yet, not a failed registration.
- `[PROFILE ICP QUALITY]`: large displacement/rotation, poor residual or low
  overlap; diagnostic only under this trial's preserved acceptance envelope.
- `[PROFILE AXIS]`: normal eigenvalues, observability fallback and fitting time.
- `[PROFILE SECTIONS]` and `[PROFILE SECTION]`: shared-fit consistency along the
  beam. A missing slice reduces the available evidence rather than aborting.
- `[PROFILE SURFACE]`: each boundary's visibility, support, signed mean offset,
  geometric RMS and measured-normal disagreement. `points=0` means unmeasured;
  its printed zero error must not be interpreted as a perfect fit.

Tune `registration.publish_debug_clouds`, `registration.debug_max_points`,
`registration.fusion_voxel_m`, `registration.icp_voxel_m` and `profile_fit.*`
in the YAML before restart. Turning debug clouds off retains scalar diagnostics.
Do not interpret a low nearest-boundary RMS alone as collision-safe geometry.
