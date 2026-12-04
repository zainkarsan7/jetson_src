# RGB / IR calibration snapshots

Standalone diagnostic; no robot commands, no TF use, no bagging and no calibration installation. It does not modify the camera driver, CameraInfo, hand-eye, production source or watchdog parameters. Robot remains parked; move the board between capture requests and keep it still until COMPLETE/RETRY.

Board: 5 columns × 7 rows, DICT_5X5_250, 55 mm squares, 41.248 mm markers. Preserve the printed board rigidly flat. Physical dimensions were confirmed by the operator. This is a new capture group: the board moved after the earlier fixed-board robot-pose comparison.

Run after sourcing ROS and the robot workspace:

```bash
python3 ~/ros2_pac_ws/src/calibration/rgb_ir_calibration/capture_node.py
```

Request a single stationary board pose:

```bash
ros2 service call /rgb_ir_calibration/capture std_srvs/srv/Trigger '{}'
ros2 topic echo /rgb_ir_calibration/status --once
```

The service acknowledges a queued request. Wait for COMPLETE before moving the board. RETRY means the snapshot cannot be used yet; adjust visibility/hold still and request another capture. Earlier snapshots are retained. `/rgb_ir_calibration/health` and `/rgb_ir_calibration/cancel` are Trigger services. Cancel stops image subscriptions and does not control the robot.

Each request temporarily subscribes locally to full RGB JPEG + CameraInfo and native IR/depth + CameraInfo. Three exposures are collected at least 350 ms apart. IR/depth timestamps must be identical; RGB must be within 1 ms of depth. Image subscriptions close BEFORE corner analysis and disk writes. Nothing subscribes to aligned full-resolution depth or sends raw image streams to WSL.

The diagnostic only publishes a small JSON status and one retained compressed preview per completed request. Preview topic: `/rgb_ir_calibration/preview/compressed`. Preview creation uses no calibration correction.

Capture output defaults to `~/ros2_pac_ws/calibration_data/rgb_ir/session_<UTC timestamp>/capture_###/`:

- Original compressed RGB bytes, lossless decoded full-RGB PNG, native IR uint16 and raw native depth in metres in each NPZ.
- Per-frame JSON with exposure stamps, untouched live intrinsics, optical frame names, ChArUco IDs/pixels/object coordinates, coverage and factory-PnP diagnostics.
- RGB/IR corner overlays, combined preview, summary and session configuration.

Corners use ChArUco local homographies WITHOUT supplying the factory intrinsics. Factory PnP is a diagnostic only and cannot reject the sample based on reprojection error. At least 12 shared RGB/IR corners are required in all three frames. More than 2 px corner movement across the triplet marks it unusable; raw snapshots remain available. Missing streams time out after 45 s; this ends only that capture, not the session. No production timing limits are changed.

Start with 12–15 distinct board placements, spanning the shared image area, distances used in practice and rotations about both board axes. Use this as an initial dataset, not a guaranteed sufficient count. Keep several distinct views aside for validation rather than fitting. Saving images/measurements does not calibrate anything; a separate offline comparison must establish an improvement before any production parameter is changed.

The capture tool does not keep a continuous image preview. Request a snapshot to check visibility, then inspect the returned preview. Avoid enabling RViz's full-resolution depth image display over the network during these tests.

Tests:

```bash
python3 test_capture.py
python3 test_capture.py --replay /path/to/earlier/native_triplet
```
