# Task Plan: StereoNet Subscription and Visualization Update

## Goal
Adjust current `hobot_stereonet` node logic by referencing `/home/youfeng/CLionProjects/12-evb/evb_test/src/stereo_perception_multi2/src/stereo_perception_multi_queue.cpp`: subscribe to stereo left/right images and camera info, publish a depth image and the attached-style vertically concatenated left/depth visualization.

## Current Phase
- Phase 9: live viewer depth-click and vertical visual — complete

## Phases
1. Current/reference code inspection
   - Read current subscriptions, callbacks, publishers, and visualization helpers.
   - Read reference multi-queue implementation for topic synchronization and publish behavior.
   - Status: complete.
2. Implementation
   - Wire left/right image and camera info subscriptions in the current node.
   - Keep inference/depth conversion consistent with existing model code.
   - Publish depth image and attached-style vertical visualization.
   - Status: complete.
3. Verification
   - Build or explain exact unavailable dependencies.
   - Run available tests or targeted compile checks.
   - Review changed C++ code.
   - Status: complete with environment-limited build.
4. Docker build verification and dependency repair
   - Build inside `hardcore_borg` (`evb_x5_system:v1.6`) where the EVB SDK should exist.
   - If files are missing, copy matching project files from `stereo_perception_multi2`.
   - Rebuild until the package compiles or a non-local external dependency blocks progress.
   - Status: complete.
5. Rectified 640x480 input adjustment
   - Disable default rectification for already-undistorted left/right image topics.
   - Wait for CameraInfo before processing separate left/right image pairs.
   - Scale CameraInfo intrinsics to the model/depth output grid before depth and point cloud calculations.
   - Status: complete.
6. Continuation cleanup and launch verification
   - Fix right rectified-image NV12 branch to check the right image type.
   - Align the main/offline launch share-directory lookup with the source package name.
   - Rebuild in the EVB Docker container after the cleanup.
   - Status: complete.
7. 3m depth scale correction
   - Use CameraInfo width/height as the calibration resolution when scaling intrinsics to the model/depth grid.
   - Add runtime disparity and depth correction parameters for residual calibration.
   - Rebuild in the EVB Docker container.
   - Status: complete.
8. live viewer bag topic adaptation
   - Inspect `script/stereonet_live_viewer.py` defaults and the target bag metadata.
   - Update the viewer so it can subscribe to topics from `rosbag_E38B4FB3945D_camera_202602061139`.
   - Run syntax/import-safe checks and record the exact launch/play commands.
   - Status: complete.
9. live viewer depth-click and vertical visual
   - Reuse StereoNet depth output for click-to-measure behavior.
   - Add local top-left-image/bottom-depth vertical composite when depth is available and `/StereoNetNode/stereonet_visual` is absent.
   - Make both the standalone depth window and vertical visual windows update the same click-depth overlay.
   - Status: complete.

## Decisions
- User explicitly requested production logic changes in this turn.
- Prefer existing local helpers such as `reference_visualization` for the attached-style grid/labels where possible.
- Preserve existing parameters/topics when compatible, and add parameters only where the reference behavior needs them.
- A 3m target displaying around 6.958m indicates a scale error of about 2.319x in `fx * baseline / disparity`; first fix calibration-resolution scaling, then use `depth_scale = true_depth / measured_depth` or `disparity_scale = measured_depth / true_depth` for residual calibration.

## Errors Encountered
| Error | Attempt | Resolution |
|---|---|---|
| Explore subagent returned empty/malformed API response | Initial repository pipeline search via agent | Continue with direct file reads/searches and record findings locally |
| Permission denied under workspace `build/` and `install/` | `colcon build --packages-select hobot_stereonet_new` from workspace root | Retried with `/tmp` build/install/log directories |
| Missing target headers `arm_neon.h` and `dnn/hb_dnn.h` | `/tmp` single-package colcon build | Build cannot complete on current x86 host without AArch64/board SDK headers; ran available visualization tests and source checks |
| `const uint8_t*` to `uint8_t*` conversion in NV12 decode | First Docker build in `hardcore_borg` | Patched the new `decode_image_msg()` NV12 call to match existing `image_conversion::nv12_to_bgr24_neon()` API |
| Linker could not find `-lalog` | Docker build reached link stage | CMake now links `/usr/hobot/lib/libalog.so.1` when present, because the container has versioned library files but no `libalog.so` linker symlink |
| ROS gtest vendor version conflict | Docker build with `--cmake-clean-cache` and default testing | Built production targets with `-DBUILD_TESTING=OFF`; package compiled and installed successfully |
| Permission denied writing install `__pycache__` | `python3 -m py_compile install/.../stereonet_live_viewer.py` | Used `ros2 run ... --help` as the installed-entry import check; source `py_compile` passed |
