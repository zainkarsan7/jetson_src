Azure / UR10e hand-eye calibration with easy_handeye2

Keep these three files together: azure_handeye.launch.py, azure_charuco.yaml,
board_pose_to_tf.py. This is a standalone launch bundle, not a colcon package.
Place the directory at ~/ros2_pac_ws/src/calibration/easy_handeye2, or adjust the
absolute launch filename below. No bringup rebuild is required.

Prerequisites
- Build and source easy_handeye2 and easy_handeye2_msgs in the ROS 2 workspace.
- Source the existing handeye_calibration_ros2 package. Its calibration_node is
  used only for ChArUco detection; its solver GUI is not started.
- Start the normal robot driver / robot_state_publisher and K4A driver.
- Leave skills and BT stopped. Move the robot yourself; this launch has no
  automatic robot-motion component and makes no approval/motion requests.
- Leave hb_sensors_macro.xacro unchanged. The existing camera mount is not an
  input to the hand-eye solve. The sampled pairs are base->tool and RGB->board.
  Removing just the camera mount from the combined URDF can create two roots.
- Do not run easy_handeye2's stock calibrate.launch.py or publish.launch.py
  alongside this bundle: the stock calibration launch adds a dummy camera TF,
  and the publisher would compete with the existing camera chain.

Board configuration
azure_charuco.yaml uses the previous session's 5x7 ChArUco board, DICT_5X5_250,
55 mm squares and 41.248 mm markers. Check these against the physical board.
columns/rows count squares, not internal chessboard corners. The board should
be flat and rigid, and fixed relative to the clamped robot base throughout.
The RGB image and camera_info must retain their matching resolution, intrinsics,
distortion and rgb_camera_link header. This workflow uses RGB/PnP, not depth/ICP.

Run
  cd ~/ros2_pac_ws
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch "$PWD/src/calibration/easy_handeye2/azure_handeye.launch.py" \
    name:=ur10e_azure_rigid_20261202

If the Jetson has no GUI, add gui:=false there. On the Ubuntu/WSL desktop with
easy_handeye2 built and the same ROS domain, launch a local copy of this bundle:
  ros2 launch /absolute/path/to/azure_handeye.launch.py \
    name:=ur10e_azure_rigid_20261202 start_backend:=false gui:=true
Keep the name and frame arguments identical on both machines. This needs only
calibration services and small sample messages across the network, not images.

Check the tracking input (camera sees the board; robot stationary):
  ros2 run tf2_ros tf2_echo rgb_camera_link azure_charuco_board
Optional detector debug image: /handeye_detector/target_detection
Optional detector status: /handeye_detector/status

Collect / validate
- Wait for 'First valid board TF published' and the server's TF-ready message.
- Take 15-25 settled, distinct poses with rotations about at least two axes.
  Include the distances and wrist orientations used by the cutting inspections.
  Keep the board visible; wait for the mechanism and detections to settle before
  each Take sample. Do not capture while the arm is moving.
- Use Park first to compare with the previous solution; compare another solver
  on the same samples if useful. Compute and Save in the easy_handeye2 GUI.
- Reserve at least five additional poses, including a return to home, for
  validation. Do not accept a result solely from fitting its own sample set.
- Validate board position and raw cloud consistency without ICP. A millimetre
  target should be assessed against observed repeatability and working range;
  the fit residual alone does not establish absolute accuracy.
- If Take sample reports TF extrapolation, wait for current board detections and
  retry while stationary. Never republish an old pose with a new timestamp.

What is published
The bridge publishes only rgb_camera_link -> azure_charuco_board on /tf, once
per valid PoseStamped, using its original image timestamp. No heartbeat timer
republishes missing measurements. No active camera extrinsic is overwritten.
To use a separate TF-capable detector instead, start its camera->board TF and
adapt this launch to omit both the legacy detector and the bridge. To use an
existing PoseStamped detector, pass start_detector:=false pose_topic:=/its/topic.

After saving
The solve returns tool0_from_rgb_camera_link. The URDF mount needs
tool0_from_camera_base = tool0_from_rgb_camera_link * rgb_camera_link_from_camera_base.
Use only the known internal camera transform in that conversion. Do not insert
the optical-frame result directly into the camera_base joint, and do not add a
second TF parent. Keep the old result until validation passes, then replace the
one calibrated_camera_mount origin and rebuild/restart the description consumers.
The clamped result measures a rigid camera mount; it does not compensate movement
of the platform relative to the independently supported workpiece after unclamping.

Upstream interfaces checked:
https://github.com/marcoesposito1988/easy_handeye2/blob/master/easy_handeye2/launch/calibrate.launch.py
https://github.com/marcoesposito1988/easy_handeye2/blob/master/easy_handeye2/easy_handeye2/handeye_sampler.py
