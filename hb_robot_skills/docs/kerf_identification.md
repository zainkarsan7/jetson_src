# Multimodal kerf identification

`skills.launch.py` starts `kerf_identification_node.py` with
`kerf_identification:=true` (default). Set it false to disable both this worker
and the new passive cut-process recording. The existing evaluator is separate.
This output identifies a **kerf-like surface trace**, not piercing, cut-through,
separation, or the absence of bridges. It does not clear a BT inspection gate,
generate residual intervals or authorize recutting.

## Inputs and geometry

Each accepted `/inspect_cut_server/observations` message contains raw aligned
RGB/depth, CameraInfo, exposure-time camera TF, corrected cut pose, physical
feature coordinates, inspection ID and attempted-plan lineage. Feature `s=0..1`
uses the same convention as the overlay/evidence code, including the existing
12.5 mm web-end clearances. Junctions outside that interval are not assessed.

The node projects a metric strip around that corrected surface into raw RGB
using the rational/plumb-bob distortion model. It searches +/-6 mm across the
cut, using dark-line contrast against both shoulders and a bounded-continuity
dynamic-programming path. A path can cross unsupported bins; those bins remain
unsupported. This is not segmentation/skeletonization or a trained model.

Depth comes directly from unique source pixels in that strip. It does **not**
require intersection with the idealized solid extrusion or a modeled back face.
A robust plane fitted to measurements on both sides removes local surface
translation/tilt. Each bin reports depth response, transverse depth derivative,
missing-data fraction and repeatable RGB/depth co-support. Missing depth never
votes for an opening. A groove or paint mark can still look like a kerf.

## Process correspondence

The cut server records at most 2,400 samples at 10 Hz while the arm-cut trajectory
is requested. It reads existing measured-joint/FK and torch snapshots, and
publishes `/cut_profile/kerf_process_history` after the shutdown sequence.
The worker is signaled to stop without joining it before torch shutdown. It
issues no services, motion or I/O commands. Its failures cannot stop a cut.

Samples are used only when cut ID, plan ID, feature, geometry/pose versions,
execution epoch and frame match the observation. Measured TCP positions are
mapped into the corrected feature coordinates; telemetry is never smeared
across the planned or recut interval. The snapshots must be fresh (250 ms) and
within 150 ms of each other. These are diagnostic data-validity checks, not
changes to motion watchdogs. Unobserved bins retain unavailable process support.
A later attempt cannot overwrite the process evidence of an earlier inspection:
history selection also requires an attempt timestamp preceding that inspection.
10 Hz is coarse process evidence and cannot resolve every short transfer pulse.
The recorded position is FK of the calibrated plasma link from measured arm
joints; it does not include height-slide extension. Normal extension does not
change the along-feature coordinate, but a tilted slide can introduce an
along-feature error. Read this as approximate spatial corroboration, not an
independent measurement of the physical cutting point.

Raw analog input volts and calibrated plasma arc voltage are distinct. The launch
configuration enables the operator-selected **3-4 V raw analog reference**:

```yaml
voltage.enabled: true
voltage.source: raw_analog  # or arc_voltage, requiring arc_voltage_valid
voltage.target: 3.5
voltage.half_width: 0.5
```

This is an experimental reference, not a calibrated cut-quality range. Set
`voltage.enabled: false` to exclude voltage; the standalone node also defaults
to disabled when launched without this configuration.

For raw analog, the sample must have a valid voltage-domain input. For arc
voltage, the explicit validity flag must be true; this implementation does not
invent a conversion or force that flag. A Gaussian proximity score is evaluated
only for fresh output-on/transfer/CUTTING samples. No arm cut requested is a
process observation, not proof that no older kerf exists at that location.

## Outputs

* `/kerf_identification/result`: typed per-bin RGB support, RGB/depth co-support,
  local response/gradient, process/arc/voltage support and lineage.
* `/kerf_identification/pixel_overlay/compressed`: raw-camera overlay; yellow
  is RGB support, green RGB+depth, grey unsupported. Cyan is the corrected
  surface, amber dashed the nominal surface, white the attempted interval.
* `/kerf_identification/camera_info`: calibration for that raw image grid.
* `/kerf_identification/strip/compressed`: flattened metric strip, not a
  camera image to be projected into 3-D. Its horizontal axis is feature s;
  vertical axis is transverse distance.

Images are encoded only when subscribed. Results are emitted after each
accepted frame and refreshed if matching process history arrives later. Each
inspection/feature gets its own accumulator; duplicate exposure stamps are not
new evidence. `KERF_LIKE_TRACE` currently requires support over at least half
the bins with a contiguous run of at least 40%. Smaller supported regions are
`PARTIAL_TRACE_CANDIDATE`. No observation is reported as a verified through cut.

`support_score` combines RGB (0.65), repeatable RGB/depth co-support (0.25) and
process corroboration (0.10), normalized over available modalities. Voltage
modulates process corroboration when valid. It is an exploratory support index,
**not a calibrated probability**, and must be read with availability counts.
The visual classification cannot be promoted by process telemetry alone.

The worker runs separately at nice 10, with one numerical-library thread, a
four-frame queue, up to four recent inspection groups and 32 frames per group.
Queue drops, processing time and plane-fit availability are logged. They affect
only this diagnostic result; existing acquisition, approvals and watchdogs are
unchanged. Parameters live in `config/kerf_identification.yaml`.

To record the new result with its image and process provenance:

```bash
ros2 bag record -s mcap \
  /kerf_identification/result \
  /kerf_identification/pixel_overlay/compressed \
  /kerf_identification/strip/compressed \
  /kerf_identification/camera_info \
  /cut_profile/kerf_process_history
```

Add `/inspect_cut_server/observations` only when raw RGB-D replay is needed;
those messages contain full images and are much larger. Older bags without
spatial process history cannot provide per-bin arc/voltage evidence. The prior
diagnostic depth subset also cannot reconstruct pixels excluded by the old
model-based ROI. Synthetic raw-frame tests cover the new extraction path;
real hardware validation remains necessary.
