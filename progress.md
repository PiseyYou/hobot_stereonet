# Progress Log

## 2026-06-05
- Invoked required skills: using-superpowers, brainstorming, systematic-debugging, test-driven-development, cpp-expert, planning-with-files, ros2-development.
- Checked session catchup; no output indicating unsynced prior planning context.
- Checked git status/recent commits; repository was clean at conversation start and recent commits include `chore: sync current project state` and S100 model merge.
- Listed project files and identified key source files:
  - `src/stereonet_component.cpp`
  - `include/stereonet_component.h`
  - `src/stereonet_process.cpp`
  - `src/image_conversion.cpp`
  - `script/render.py`
  - `.worktrees/reference-visual-mode/src/reference_visualization.cpp`
- Direct Explore subagent failed with malformed API response; continued direct investigation.
- Read current root visualization/inference code and reference worktree visualization code.
- Created persistent planning files per planning-with-files skill.

## 2026-06-09
- Invoked required skills: using-superpowers, cpp-expert, ros2-development, planning-with-files.
- Checked session catchup; no output indicating unsynced prior planning context.
- User requested implementation: reference `stereo_perception_multi_queue.cpp`, subscribe stereo images and info, publish depth and attached-style concatenated visualization.
- Updated `task_plan.md` from investigation-only mode to implementation mode.
- Added left/right image subscriptions, stereo timestamp pairing, image decoding, and left/right CameraInfo handling in `StereoNetNode`.
- Adjusted `pub_visual_image()` to publish the attached-style vertical composite: top left image, bottom depth colormap, depth grid/labels on both panels.
- Updated main launch defaults to use separate left/right image and CameraInfo topics while keeping the combined stereo topic available behind a parameter.
- Build attempt from workspace root failed before compilation because existing `build/hobot_stereonet_new` and `install/hobot_stereonet_new` paths are not writable by the current user.
- Retried `colcon` with `/tmp` build/install/log directories; compilation stopped on missing target SDK headers `arm_neon.h` and `dnn/hb_dnn.h`.
- Ran `test/test_reference_visualization.cpp` manually with OpenCV and gtest: 5 tests passed.
- Ran `git diff --check`: passed.

## 2026-06-09 Docker Verification
- User pointed to Docker container `hardcore_borg` from image `evb_x5_system:v1.6`.
- Container bind mount maps host workspace `/home/youfeng/CLionProjects/12-evb/evb_test` to `/open_explorer`.
- First Docker build reached target SDK compilation but failed in new `decode_image_msg()` because `ConstSharedPtr` image data is `const uint8_t*` while `image_conversion::nv12_to_bgr24_neon()` takes `uint8_t*`.
- Patched the NV12 decode call with `const_cast<uint8_t*>` to match the existing conversion API.
- Docker build then reached link stage and failed on `-lalog`; container has `/usr/hobot/lib/libalog.so.1` and `/usr/hobot/lib/libalog.so.1.0.1`, but no unversioned `libalog.so`.
- Updated `CMakeLists.txt` to link `/usr/hobot/lib/libalog.so.1` when it exists, otherwise fall back to `alog`.
- A clean-cache Docker build with default testing failed inside ROS `gtest_vendor` because the container mixes `/opt/ros/humble/src/gtest_vendor` sources with `/usr/include/gtest` headers.
- Rebuilt production targets with `-DBUILD_TESTING=OFF`: `colcon build --packages-select hobot_stereonet_new --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF` completed successfully.
- Confirmed installed artifacts in `/open_explorer/install/hobot_stereonet_new`: `stereonet_model_node`, `stereonet_model_component_node`, `stereonet_model_intra_sub_node`, `data_collection`, `libstereonet_model.so`, and `libstereonet_model_intra_sub.so`.

## 2026-06-09 Rectified 640x480 Adjustment
- User clarified left/right images are already undistorted/rectified 640x480.
- Determined previous default `need_rectify=True` was not suitable because it would rectify already-rectified image topics a second time.
- Changed `need_rectify` defaults to `False` for the node and main launch file.
- Added `wait_for_camera_info` default `True` so separate left/right image inference waits until CameraInfo has arrived.
- Added scaled-intrinsics helper and changed depth/point cloud math to use intrinsics scaled from the 640x480 CameraInfo frame to the model/depth output grid.
- Rebuilt in Docker: `colcon build --packages-select hobot_stereonet_new --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded.

## 2026-06-10 Continuation Cleanup
- User asked to continue after the previous work.
- Re-read `task_plan.md`, `findings.md`, and `progress.md`; previous implementation was complete but still worth checking for small integration risks.
- Fixed `pub_rectified_image()` right-image NV12 branch to check `right_sub_img.image_type` instead of the left image type.
- Updated the main `stereonet_model.launch.py` and `stereonet_offline_infer.launch.py` package share lookups from historical `hobot_stereonet` to current source package `hobot_stereonet_new`.
- Ran `git diff --check`; passed.
- Rebuilt in Docker container `hardcore_borg` with `colcon build --packages-select hobot_stereonet_new --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded in about 3 minutes.
- Build warnings remain in pre-existing printf-style log format strings in `pcl_filter.h` and `stereonet_component.cpp`, but they did not block compilation.

## 2026-06-11 Remote No-Output Diagnosis
- User reported `ros2 launch hobot_stereonet_new stereonet_model.launch.py log_level:=info` starts and prints calibration/model startup, but then has no output.
- Local launch defaults currently set `use_separate_image_topics=False` and `use_compressed_image_topics=True`; therefore the node subscribes compressed left/right topics by default, not raw `/image_rect` topics.
- `pub_visual_image()`, `pub_depth_image()`, and `pub_pointcloud2()` all return early when their publishers have no subscribers, so lack of output in the launch console can also happen while inference is running.
- Next step: run remote ROS graph/topic checks through SSH to verify actual subscriptions, publishers, CameraInfo availability, and whether output topics publish when subscribed.
- Remote ROS graph shows two duplicate `/StereoNetNode` processes are running, both from `hobot_stereonet_new`.
- Both StereoNet processes use the same generated launch parameters: `use_compressed_image_topics=true`, `use_separate_image_topics=false`, `wait_for_camera_info=true`.
- ROS graph shows the configured raw `/camera_sensors/rotation/sc132gs/{left,right}/image_rect` topics are unknown; only `/camera_sensors/rotation/sc132gs/{left,right}/image_rect/compressed` and CameraInfo exist.
- Output topics `/StereoNetNode/stereonet_visual`, `/StereoNetNode/stereonet_depth`, and `/StereoNetNode/stereonet_pointcloud2` have two publishers and zero subscribers. This matches the code's early-return behavior in the publish functions.
- Error: this board's `ros2 topic hz` command does not accept `--qos-reliability`; retry without unsupported flags or use `ros2 topic echo --once`.
- Remote `ros2 topic echo` confirmed raw `/camera_sensors/sc132gs/{left,right}/image_raw` and raw CameraInfo can be received with best-effort QoS.
- Remote `ros2 topic echo` did not receive StereoNet visual/depth frames during the sampling window; combined evidence points to input pairing not reaching inference/publish.
- Patched local code to use reliable QoS for compressed image subscriptions, increase default stereo-pair tolerance from 0.03s to 0.20s, add throttled pair-wait/enqueue diagnostics, warn if no image input mode is enabled, and correct both left/right NV12 branch checks in `pub_rectified_image()`.
- Ran `git diff --check`: passed.
- Rebuilt in Docker container `hardcore_borg`: `colcon build --packages-select hobot_stereonet_new --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded in 3min17s. Remaining warnings are pre-existing printf-format/system-return warnings.

## 2026-06-12 3m Depth Bias Correction
- User reported a true 3m target displaying around 6.958m in the depth visualization.
- Inspected depth conversion and confirmed the core formula is `1000 * fx * baseline / disparity`.
- Updated `get_scaled_intrinsics()` to use `CameraInfo.width/height` as the calibration resolution when available, falling back to the incoming image size only when CameraInfo dimensions are absent.
- Updated CameraInfo callbacks to store calibration dimensions and include them in startup warnings.
- Added runtime calibration parameters: `camera_info_width`, `camera_info_height`, `disparity_scale`, `disparity_offset`, `depth_scale`, and `depth_offset_mm`.
- Applied disparity correction before depth conversion and depth correction after conversion; added finite/positive checks and 16-bit clamp to avoid wrapping invalid large depth values.
- Added the new parameters to `launch/stereonet_model.launch.py` with default calibration size 1280x720, matching the existing default intrinsics scale unless live CameraInfo overrides it.
- Ran `git diff --check`: passed.
- Rebuilt in Docker container `hardcore_borg`: `colcon build --packages-select hobot_stereonet_new --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded in 3min11s. Remaining warnings are pre-existing printf-format/system-return warnings.

## 2026-06-12 Live Viewer Bag Topic Adaptation
- User requested updating `script/stereonet_live_viewer.py` so it subscribes to bag `rosbag_E38B4FB3945D_camera_202602061139` and displays normally.
- Located the target viewer at `script/stereonet_live_viewer.py`.
- Located the target bag at `/home/youfeng/debug/06/11/bag/rosbag_E38B4FB3945D_camera_202602061139`.
- Read bag metadata and confirmed the displayable image topics are compressed left/right rectified image topics, not raw `sensor_msgs/Image`.
- Updated `script/stereonet_live_viewer.py` to import `CompressedImage`, default to the bag's left/right compressed topics, and decode compressed frames with OpenCV.
- Ran `python3 -m py_compile script/stereonet_live_viewer.py`: passed.
- Rebuilt/install-synced the package in Docker container `hardcore_borg`: `colcon build --packages-select hobot_stereonet_new --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded.
- Ran `ros2 run hobot_stereonet_new stereonet_live_viewer.py --help`: passed.
- Attempted `python3 -m py_compile` on the installed script, but the root-owned install `__pycache__` directory caused `Permission denied`; source compile and installed `ros2 run` import check both passed.
- Played the bag and ran a one-frame subscriber/decode probe against `/camera_sensors/rotation/sc132gs/left/image_rect/compressed`; decoded shape was `(480, 640, 3)` with dtype `uint8`.

## 2026-06-12 Live Viewer Depth Click and Vertical Visual
- User requested adding the previous depth measurement behavior, mouse-click depth display, and previous top/bottom stitched visualization.
- Updated `script/stereonet_live_viewer.py` with local reference-style depth colorization, 6x5 grid labels, and vertical left/depth composition.
- Added click handling for vertical visual windows so clicks on either the upper image panel or lower depth panel map back to `/StereoNetNode/stereonet_depth` coordinates.
- Kept existing standalone depth-window click behavior and shared the click overlay across depth and visual windows.
- Increased default `--max-image-height` to 960 so a 640x960 vertical composite can display at full size by default.
- Ran `python3 -m py_compile script/stereonet_live_viewer.py`: passed.
- Ran a synthetic helper test for `_compose_vertical_visual()`: output shape `(960, 640, 3)`, dtype `uint8`.
- Rebuilt/install-synced in Docker container `hardcore_borg`: `colcon build --packages-select hobot_stereonet_new --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`; build succeeded.
- Ran `ros2 run hobot_stereonet_new stereonet_live_viewer.py --help`: passed and showed the new vertical-view description.

## 2026-06-15 Bag Depth Error Analysis
- Re-read planning notes and core StereoNet code paths for depth conversion, CameraInfo handling, compressed stereo pairing, and visualization click behavior.
- Ran `ros2 bag info` on `/home/youfeng/debug/06/11/bag/rosbag_E38B4FB3945D_camera_202602061139`; confirmed it contains compressed rectified stereo image topics and left/right CameraInfo.
- Played the bag at low rate and echoed one left/right CameraInfo pair. The bag calibration is 640x480 with `fx=249.388391` and baseline about `0.079956 m`.
- Compared this with launch defaults and the code path in `update_stereo_camera_info()`/`convert_depth()`.
- Concluded that large errors are explained by a combination of wrong/stale calibration factor when CameraInfo is not actually consumed, model/local disparity errors on boundary/low-texture/occluded regions, and single-pixel depth readout.

## 2026-06-15 New Bag Recheck
- User provided new bag `/home/youfeng/debug/06/15/rosbag2_2026_06_15-11_00_53/` and clarified both 3m and 4m have similar error.
- Ran `ros2 bag info`, read metadata, and queried sqlite topic/message counts.
- Parsed messages with local `rosbag2_py`/`rclpy` Python APIs.
- Confirmed the bag contains 443 published StereoNet depth/visual/pointcloud frames plus left/right rectified compressed images and CameraInfo.
- Extracted left/right CameraInfo: `640x480`, `fx=249.388391`, `baseline=0.079956877m`, factor `19940.317 mm*px`.
- Sampled `/StereoNetNode/stereonet_depth`: encoding `mono16`, size `640x480`; at `(329,198)` later frames are about `4.4m-4.5m`, with 21x21 ROI median nearly matching the single pixel.
- Exported debug snapshots to `/tmp/stereonet_bag_0615_analysis` for frames 1, 80, 160, 200, 240, 280, 320, 360, 400, and 440.
- Determined the current evidence favors a multiplicative disparity/depth scale bias, not a fixed additive depth offset and not missing CameraInfo in this recorded run.

## 2026-06-15 640x480 to 640x384 Crop Fix
- User clarified the model input is `640x384` and deployment should crop `640x480` rectified images to `640x384`, not resize them.
- Updated `StereoNetNode::inference()` to center-crop BGR left/right images to the model input size when the input is larger than the model. It records the crop ROI in `sub_image`.
- Updated intrinsic scaling so crop mode subtracts the ROI origin and scales relative to the ROI size. For the bag's `640x480 -> 640x384` case, this keeps `fx/fy` unchanged and maps `cy` to `cy - 48`.
- Updated full-size depth/image-size disparity mapping so model output `640x384` is embedded back into the original `640x480` frame at the crop ROI instead of being stretched to 480 height.
- Updated point-cloud color alignment to use the same crop ROI.
- Ran `git diff --check` successfully.
- Local `g++ -fsyntax-only` cannot run on this host because `arm_neon.h` is unavailable. Docker verification was not available because no EVB Docker container is currently running.
