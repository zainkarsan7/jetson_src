# RGB/IR correction candidate, 2026-12-02

This is a local implementation awaiting Jetson validation. The correction is
disabled by default. It does not update the camera's factory EEPROM, robot
calibration, TCP, or URDF hand-eye mount. Watchdogs, QoS and verdict thresholds
are unchanged.

## Selection and rollback

The driver has two read-only startup parameters:

* `rgb_ir_correction_enabled`: default `false`.
* `rgb_ir_correction_file`: an absolute path to an OpenCV YAML correction file.

For a future validation run using this package's launch file:

```bash
ros2 launch azure_kinect_ros2_driver_codex k4a_device_launch.py \
  rgb_ir_correction_enabled:=true
```

That launch supplies the installed `config/rgb_ir_20261202.yml`. A different
launcher must pass both parameters, along with NFOV_UNBINNED and 720P. Disable
the parameter and restart the camera to restore factory sensor extrinsics.
Restart consumers/TF buffers when changing calibration; do not compare cached
clouds produced under different calibration settings as if they shared geometry.
The separate distortion-aware projection fix in perception remains active.

An enabled correction requires matching factory intrinsics, distortion,
resolution and inter-camera extrinsics. A missing, invalid or mismatched file
fails startup with an explicit error. It does not silently fall back. The
factory calibration fingerprint ties this candidate to the measured camera;
it is not a general correction for other Azure cameras or resolutions.

## What changes

The file contains an absolute `RGB <- native depth` rigid transform, with a
row-major rotation matrix and translation in **metres**. The SDK uses
millimetres internally; the loader performs the conversion. This is not an
8 mm offset added to each depth pixel. Native measured depth and both cameras'
intrinsics/distortion remain unchanged.

The override is applied before constructing `k4a::transformation`. All SDK
sensor-pair transforms and camera-reference extrinsics are kept consistent.
Consequently aligned depth, registered color, cropped RGB-D and SDK point clouds
use the same correction. Native depth/IR images stay native.

The existing TF chain anchors the camera through its depth frame. Simply changing
RGB/depth TF and alignment together would cancel the correction in world space.
The driver therefore uses:

```
base_from_depth_new = base_from_depth_factory
                    * inverse(rgb_from_depth_factory)
                    * rgb_from_depth_corrected
```

This preserves the existing `camera_base <- rgb_camera_link` hand-eye mapping
while correcting the depth camera's pose. Both IMU poses relative to RGB remain
unchanged. No extra competing TF broadcaster is introduced. The startup log
reports `[RGB IR CALIBRATION] mode=... id=... anchor=rgb handeye_unchanged=1`.

## Consistent raw-image projection

Registration into the RGB image does not remove RGB lens distortion. The
perception converters previously used `(u-cx)/fx, (v-cy)/fy` despite receiving
nonzero rational distortion coefficients. `rgbd_projection.hpp` now supplies a
bounded per-worker cached ray table and matching forward projection for:

* profile observation and validated RGB-D clouds;
* native depth cloud conversion;
* sparse kerf rays, dense feature depth profiles and projected cut-edge overlays.

The driver already shifts the principal point for the central crop. Projection
uses that cropped K directly and preserves D; it does not subtract the crop
twice. Raw pixels are not rectified or resampled a second time. Inversion failures
produce missing samples rather than displaced points. No evidence thresholds
were adjusted. Overlays still draw line segments between projected endpoints;
they are predicted feature edges, not detected kerfs.

## Evidence and limits

Candidate: `extrinsics_only`, trained on board placements 1–12, with placements
13–15 held out. RGB and IR K/D were fixed, and no measured depth was used for
the fit. `calibration/rgb_ir_calibration/export_driver_correction.py` reproducibly
exports this candidate from the saved JSON and refuses changed intrinsics.

Local replay of 12 saved exposures (four robot poses) evaluated 12,000 native
depth pixels through factory and corrected SDK projections: maximum XYZ
difference from the independent diagnostic calculation was **0.000249 mm**.
This tests implementation equivalence, not physical accuracy.

Actual SDK image alignment on the first saved exposure, using software OpenGL,
gave **14.593 mm factory vs 6.294 mm corrected** median depth-minus-RGB-board-plane
offset on the same 13,029 RGB pixels. Native depth was unchanged. This reproduces
the diagnostic improvement after rasterization into the aligned image.

The residual is not zero. Earlier multi-pose checks did not show uniform
improvement in world-frame plane consistency. This candidate may absorb some
intrinsic/board-detection error; it does not establish millimetre cutting accuracy
or remove the need for fixed-board cross-pose validation on the Jetson.

## Tests

Driver tests cover disabled byte-identical behavior, camera/mode mismatch,
RGB hand-eye and IMU preservation, inverse/triangle consistency and real SDK
point projection. Optional saved-data tests take:

```
RGB_IR_REPLAY_INPUT=/absolute/native_replay.txt
RGB_IR_NATIVE_IMAGE=/absolute/native_depth.bin
RGB_IR_ALIGNED_OUTPUT=/absolute/output_prefix
```

The first input is generated with `prepare_driver_replay.py`. The image is a
640x576 row-major little-endian uint16 millimetre native depth frame. The SDK
alignment test needs a working OpenGL 4.4 runtime; local WSL required
`LIBGL_ALWAYS_SOFTWARE=1` for that test process. No camera is opened by these tests.
`check_aligned_replay.py` computes the identical-pixel plane comparison.

Perception tests cover rational distortion against OpenCV, crop equivalence,
cache invalidation, zero distortion, malformed calibration, padded rows,
32FC1 metres and big-endian 16UC1 millimetres. Kerf tests verify that projected
edges and sampled evidence use the same distorted pixel grid.

SDK references: [calibration transform direction](https://microsoft.github.io/Azure-Kinect-Sensor-SDK/master/structk4a__calibration__t.html)
and [transformation construction](https://microsoft.github.io/Azure-Kinect-Sensor-SDK/master/group___functions_ga853a1a5b6d521bbdf523a69e890c4f10.html).
