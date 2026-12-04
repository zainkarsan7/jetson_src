# Stationary ChArUco comparison

Standalone, on-demand diagnostic. It never commands motion, publishes TF, changes calibration, or modifies the production scene/watchdogs. No rosbag, ICP, or cloud fusion. A persistent best-effort `/k4a/rgbd` subscription retains only the latest synchronized pair; image processing runs only during a requested capture, with OpenCV/BLAS threads limited to one.

The configured board is **5 columns × 7 rows, DICT_5X5_250, 55 mm squares, 41.248 mm markers**. Check these against the physical board. Keep the board and robot support fixed throughout a session. The frame for comparisons is **`ur10e_base`**, not `ur10e_base_link` or `world`.

## Run and capture

No colcon build is needed. With the ordinary robot TF, joint states and camera driver already running on the Jetson:

```bash
bash ~/ros2_pac_ws/src/calibration/charuco_comparison/run_comparison.sh
```

If the diagnostic is already running, do not start a second copy. Check it with:

```bash
ros2 service call /charuco_comparison/health std_srvs/srv/Trigger '{}'
```

After manually reaching each pose, request one capture:

```bash
ros2 service call /charuco_comparison/capture std_srvs/srv/Trigger '{}'
ros2 topic echo /charuco_comparison/status
```

The service response means **queued**, not complete. Wait for `state: complete` in the JSON status before moving. Three fresh frames are taken after two seconds of settled joint feedback. Movement or a feedback gap discards this partial capture and restarts settling; prior captures remain intact. The 60-second request timeout is configurable and does not affect robot control. To cancel a capture:

```bash
ros2 service call /charuco_comparison/cancel std_srvs/srv/Trigger '{}'
```

The worker waits up to `tf_wait_s: 2.0` for the **exact exposure-time** transform while callbacks continue receiving TF. It never falls back to the latest TF. `/health` may show `image_time_tf_available: false` when the newest image is ahead of arriving TF; `tf_chain_available` checks connectivity only. Each saved frame records actual TF lookup elapsed time.

Keep the full-resolution K4A DepthCloud display disabled in network RViz during this comparison. In the setup check, its subscription to `/k4a/depth_to_rgb/image_raw` coincided with approximately 950 ms camera processing and no RGBD output; disabling it restored local composite delivery and about 38 ms processing. The diagnostic publishes a compressed annotated snapshot after each capture.

Use a few distinct, reachable orientations with the board visible in the RGBD crop, then repeat the first pose. A fixed board must not move with the tool. At least eight non-collinear ChArUco corners are required; a full board is preferable. Maintain the same calibration, camera settings, rigid mounting and board dimensions throughout. A board move requires a new diagnostic session.

## What is compared

1. RGB ChArUco PnP, using **live cropped CameraInfo K and D**. Transform its pose into `ur10e_base` using **TF at the exposure timestamp**, never the latest TF. Save the camera/tool/base chain and closure for checking the exact active extrinsics.
2. Aligned depth from that **same SDK RGBD capture**, converted to metres and unprojected using the same camera model. Report signed distances to the RGB-derived board plane, depth validity, and an independently fitted depth-plane normal/offset. Positive depth residual means behind the RGB plane, away from the camera. Gross outliers are excluded only from the independent plane fit, never from raw residual statistics.
3. A separate **uncorrected pinhole** unprojection residual, to expose the effect of ignoring distortion in the existing perception conversion.
4. Between-pose differences of the RGB-derived board centre XYZ and orientation in `ur10e_base`. Also report within-pose spread, reprojection errors, both planar IPPE candidate errors, and calibration fingerprints.

An infinite plane does **not** determine lateral translation. Depth normal residual is not a full XYZ camera calibration test. Cross-pose RGB board drift can involve hand-eye/kinematics, mounting movement, timestamp errors, PnP ambiguity or board geometry; this diagnostic separates these measurements without automatically assigning a cause. Small RGB reprojection error alone does not prove correct physical scale or extrinsics.

Joint settling only confirms the arm joints are stationary; it does not measure residual flex of an unclamped platform. The operator should allow the physical support/board to settle before requesting capture.

## Output

The startup log and `/charuco_comparison/health` identify the session directory under:

`~/ros2_pac_ws/.codex_charuco_comparison_20261202/captures/session_.../`

Each `pose_NNN/` contains three original RGB PNGs, corner/axis overlay PNGs, JSON camera/TF/PnP/depth measurements, and compressed NPZ arrays of **unmodified aligned depth**, selected pixel positions, projected/observed 3-D samples and signed residuals. The session `comparison.json` compares all completed poses with the first. `config.yaml` and `environment.json` preserve settings and OpenCV version. A waiting PNG helps diagnose board visibility when detection fails. No continuous image files are saved.

An annotated snapshot is published on `/charuco_comparison/preview/compressed` after each completed capture. Raw frames and numerical samples on disk remain the authoritative diagnostic evidence.

Offline tests (no ROS graph):

```bash
python3 ~/ros2_pac_ws/src/calibration/charuco_comparison/test_comparison.py
```
