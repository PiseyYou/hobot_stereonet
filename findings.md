# Findings: StereoNet Visualization Mismatch

## Repository Context
- Main package is a ROS2 C++ package under `/home/youfeng/CLionProjects/12-evb/evb_test/src/hobot_stereonet`.
- User request: ignore ROS2 interface details and compare the algorithmic/data flow from stereo input to final top/bottom visualization.
- Existing docs include `docs/plans/2026-06-04-reference-visual-mode-design.md`, which describes a prior intended reference-style visualization mode.
- A `.worktrees/reference-visual-mode` worktree exists and contains `reference_visualization.h/.cpp` plus changes in `stereonet_component.cpp` and `CMakeLists.txt` that are not present in root.

## Current Root Pipeline
1. `StereoNetNode::stereo_image_cb()` decodes stereo image if needed, splits combined image based on `stereo_combine_mode_`, clones left/right, and enqueues inference data.
2. `StereoNetNode::inference()` resizes BGR left/right to model input size if needed, converts BGR to NV12 in `StereonetProcess::stereonet_inference()` when not already NV12.
3. `StereonetProcess::stereonet_inference()` packs left/right NV12 according to model input tensor type, runs DNN inference, postprocesses to `points` disparity values.
4. `StereoNetNode::convert_depth()` converts disparity to depth with `depth_mm = 1000 * camera_fx * base_line / disparity` for positive disparity. It stores model-size depth in `model_depth_img` and optionally resizes to original image size in `depth_img`.
5. `StereoNetNode::pub_visual_image()` builds a `bgr_image.rows * 2` by `bgr_image.cols` BGR image: top is the left image, bottom is a JET color rendering from disparity when `render_type_ == 0` (default), disparity percentile mode when `render_type_ == 1`, or depth percentile mode otherwise. Grid/labels are drawn on both panels.

## Likely Mismatch Points
- Root default `render_type_ == 0` uses raw disparity linear scaling (`convertTo(CV_8UC1, visual_alpha_, visual_beta_)`), while the reference/right-style image appears depth-color based with black invalid regions and smoother near-to-far color semantics.
- In root, invalid/speckle masking only runs when `render_need_filter_ && render_type_ > 0`, so default `render_type_ == 0` can render invalid disparity as colored/black inconsistently compared with reference depth rendering.
- Root grid is based on `step_num = 6` for both x and y, producing 6x6 divisions internally, but labels start at 1 by default (`depth_type_point_`), so displayed rows/columns differ from a 6-column x 5-row reference-style grid.
- Root label values default to single-point depth samples (`depth_type=point`), which are noisy/sparse and can differ greatly from reference ROI median/region values.
- Root depth labels use `model_depth_img`, not `depth_img`, inside `pub_visual_image()`. This is okay after inference resize to model size, but if display and depth sizes diverge it can create ROI/index mismatch risk. The reference worktree handles resizing depth for visualization and labels.

## Reference Worktree Observations
- `.worktrees/reference-visual-mode/src/reference_visualization.cpp` implements helpers:
  - `visualize_depth(depth_mm, output_size)` using inverse-depth normalization over 0.35m..6.0m and JET colormap.
  - `draw_depth_grid(image, depth_mm)` with 6 columns x 5 rows and ROI median labels for columns 1..5.
  - Fallback depth by row when ROI has no valid depth.
- `.worktrees/reference-visual-mode/src/stereonet_component.cpp` gates behavior with `reference_visual_mode_`: reference mode uses depth-based bottom panel and reference grid; otherwise it keeps old rendering.
- `.worktrees/reference-visual-mode/CMakeLists.txt` adds `src/reference_visualization.cpp` to `stereonet_model_node` and `stereonet_model` targets and sets C++17.

## Open Questions
- Does the user want the reference-style behavior always enabled by default, or switchable via a flag? The prior design made it switchable and default-off.
- Does the current target codebase need a non-ROS standalone entrypoint/API, or does “不用ros2的接口” mean the comparison/fix should focus on pure image-processing helpers and not topic/message wiring?

## 2026-06-09 Implementation Findings
- Current `hobot_stereonet` subscribes one combined `sensor_msgs/Image` in `StereoNetNode::stereo_image_cb()` and splits it by `stereo_combine_mode_`.
- Current `pub_visual_image()` already uses `reference_visualization::compose_reference_layout()`, which generates a reference-style composite from left BGR image and `CV_16UC1` depth.
- Current `pub_depth_image()` publishes depth as `mono16`; `pub_func()` publishes visual, depth, point cloud, and rectified images after converting disparity to depth.
- Reference `stereo_perception_multi_queue.cpp` keeps separate left/right callbacks, caches latest frames, checks timestamp difference, decodes to BGR, and pushes a stereo pair into bounded queues. Camera info is subscribed for left and right separately and used to update camera parameters.
- Target change should add a separate left/right image subscription path while preserving the existing combined-image path for compatibility.
- `PROJECT_DOCUMENTATION.md` already suggested separate left/right topic parameters as a future path, but current code had not implemented it.
- `inference()` currently records `origin_width/origin_height` after resizing images to model input. For separate camera topics, preserving pre-resize dimensions is important so published `~/stereonet_depth` and visualization align with input image dimensions.
- Current launch already has a modified `save_image_dir` parameter and other working-tree visualization changes; new edits should avoid disturbing those.

## 2026-06-10 Continuation Findings
- The source package name is `hobot_stereonet_new`; the main launch previously still resolved config/model paths with historical package name `hobot_stereonet`, which can fail after source install.
- `stereonet_model.launch.py` now resolves its share directory from `hobot_stereonet_new`; `stereonet_offline_infer.launch.py` includes the main launch from the same package name.
- `pub_rectified_image()` had a small right-image branch typo: it tested the left image type before publishing the right rectified image as NV12. The branch now checks the right image type.

## 2026-06-11 Remote Runtime Findings
- Remote host `bestmow` had two running `hobot_stereonet_new/stereonet_model_node` processes with the same ROS node name `/StereoNetNode`, one started on 2026-06-10 and one on 2026-06-11 16:09 CST.
- Both running nodes use generated launch params with `use_compressed_image_topics=true`, `use_separate_image_topics=false`, `wait_for_camera_info=true`, and `stereo_pair_time_tolerance_sec=0.03`.
- The ROS graph shows no raw `/camera_sensors/rotation/sc132gs/{left,right}/image_rect` topics. The configured compressed rect topics are dynamic: left sometimes has a publisher but echo reports lost messages, and right was observed with no publisher in one `topic info` snapshot.
- Raw `/camera_sensors/sc132gs/{left,right}/image_raw` and raw CameraInfo topics can be received with sensor/best-effort QoS.
- Output topics `/StereoNetNode/stereonet_visual`, `/StereoNetNode/stereonet_depth`, and `/StereoNetNode/stereonet_pointcloud2` have publishers but no subscribers during launch-only testing. The code intentionally returns without publishing visual/depth/pointcloud when subscriber count is zero.
- StereoNet logs from 2026-06-10 show `left/right compressed image delay too large: +/-0.1666 s` while the configured tolerance was 0.03 s. That can permanently prevent stereo pair enqueueing even when both compressed streams exist.

## 2026-06-12 3m Depth Bias Findings
- The reported 3m scene showing about 6.958m is a scale error of `6.958 / 3.0 = 2.319x`.
- `StereoNetNode::convert_depth()` correctly uses `Z_mm = 1000 * fx * baseline / disparity`, so a near-constant depth ratio error usually means one of these is scaled incorrectly: `fx`, `baseline`, or the model disparity units.
- Previous code scaled intrinsics from the input image size to the depth grid. That is only correct when `CameraInfo.p` is already expressed in the same resolution as the incoming image. If CameraInfo is still in a 1280-wide calibration frame while inference receives 640-wide rectified images, `fx` is about 2x too large and depth is overestimated by about 2x.
- The node now records `CameraInfo.width/height` and scales `camera_fx/camera_fy/camera_cx/camera_cy` from that calibration resolution to the depth grid. Launch defaults expose `camera_info_width` and `camera_info_height` for cases where CameraInfo is unavailable or incomplete.
- Residual model/camera bias can be corrected without recompiling via `disparity_scale`, `disparity_offset`, `depth_scale`, and `depth_offset_mm`.
- For the exact observed screenshot before any other correction, a single-point residual correction would be `depth_scale := 3.0 / 6.958 = 0.4312` or equivalently `disparity_scale := 6.958 / 3.0 = 2.3193`. Prefer multi-distance fitting for production.

## 2026-06-12 Live Viewer Bag Topic Findings
- User requested adjusting `script/stereonet_live_viewer.py` topic subscription for bag `rosbag_E38B4FB3945D_camera_202602061139` and making it display normally.
- `script/stereonet_live_viewer.py` currently defaults to StereoNet output topics such as `/StereoNetNode/stereonet_visual` and `/StereoNetNode/stereonet_depth`, so directly playing a camera-only bag would not show images unless topics are passed manually.
- The target bag directory is `/home/youfeng/debug/06/11/bag/rosbag_E38B4FB3945D_camera_202602061139`.
- `ros2 bag info` shows the bag contains compressed stereo rectified images only: `/camera_sensors/rotation/sc132gs/left/image_rect/compressed` and `/camera_sensors/rotation/sc132gs/right/image_rect/compressed`, each with 464 `sensor_msgs/msg/CompressedImage` messages.
- The viewer now treats topics ending in `/compressed` or `/compressedDepth` as `CompressedImage` subscriptions and decodes them with `cv2.imdecode()`.
- A live probe while playing the bag decoded one left frame successfully as shape `(480, 640, 3)`, dtype `uint8`, format `bgr8; jpeg compressed bgr8`.
- Follow-up request added previous-style depth measurement and vertical top/bottom visualization to the viewer.
- The viewer now composes a local `StereoNetNode_stereonet_visual_local` window from the selected left image plus `/StereoNetNode/stereonet_depth` when the node has depth output but no `/StereoNetNode/stereonet_visual` frame is being received.
- The local composite follows the reference behavior closely enough for debugging: top panel is BGR left image, bottom panel is inverse-depth JET color from 0.35m to 6.0m, and both panels use a 6-column x 5-row grid with ROI median depth labels in columns 1..5.
- Mouse clicks on `/StereoNetNode/stereonet_depth`, `/StereoNetNode/stereonet_visual`, or the local composite update a shared depth readout and crosshair overlay.

## 2026-06-15 Bag Depth Error Analysis
- Target bag: `/home/youfeng/debug/06/11/bag/rosbag_E38B4FB3945D_camera_202602061139`.
- `ros2 bag info` shows 464 left/right compressed rectified frames plus 464 left/right `CameraInfo` messages. The usable image topics are `/camera_sensors/rotation/sc132gs/{left,right}/image_rect/compressed`.
- Sample left/right `CameraInfo` from the bag is `width=640`, `height=480`, `fx=fy=249.388391`, `cx=318.965918`, `cy=241.636782`.
- Right projection `P[3] = -19.940317`; baseline from `(right.P[3] - left.P[3]) / left.P[0]` is about `0.079956 m`. The correct bag factor is therefore `fx * baseline * 1000 ~= 19940 mm*px`.
- Launch defaults are `fx=527.1931`, `baseline=0.119893`, `camera_info_width=1280`, `camera_info_height=720`. If live CameraInfo is not received or is not used, this gives a very different depth factor and can bias distance.
- A true 3m target requires disparity `~6.65 px` with the bag calibration. A 6.958m readout means the model/lookup used disparity `~2.87 px`, roughly `0.43x` the expected disparity at that pixel.
- The screenshots are single-pixel click readouts near object boundaries/low-texture or occluded regions. A few-pixel disparity hole or mismatch is enough to make a 3m obstacle appear 6-7m locally.
- Current code already has the correct shape for the main calibration fix: wait for left/right CameraInfo, compute baseline from the projection matrices, use CameraInfo width/height for intrinsics scaling, and expose `disparity_scale/depth_scale` for residual fitting.
- Remaining practical risks: starting playback after CameraInfo has passed, using stale launch defaults with `wait_for_camera_info:=False`, model receiving 640x480 images resized to its expected 640x352 input, single-pixel measurement, and lack of confidence/speckle filtering in the published depth map.

## 2026-06-15 New Bag Depth Error Analysis
- User-provided bag for this turn: `/home/youfeng/debug/06/15/rosbag2_2026_06_15-11_00_53/`.
- `ros2 bag info` shows duration `160.344873584s`, start `2026-06-15 11:00:54.472197553`, and `6047` messages.
- The bag includes both inputs and StereoNet outputs:
  - `/camera_sensors/rotation/sc132gs/{left,right}/image_rect/compressed`
  - `/camera_sensors/rotation/sc132gs/{left,right}/camera_info`
  - `/StereoNetNode/stereonet_depth`, `/StereoNetNode/stereonet_visual`, `/StereoNetNode/stereonet_pointcloud2`
  - `/StereoNetNode/rectified_image`, `/StereoNetNode/rectified_right_image`
- StereoNet output count is `443` for each output topic, so the bag can be analyzed directly without rerunning model inference.
- Sample `CameraInfo` from the bag is `640x480` with `fx=fy=249.388391`, `cx=318.965918`, `cy=241.636782`, and right `P[3]=-19.940317`, giving `baseline=0.079956877m`.
- Therefore the correct depth factor for this bag is `fx * baseline * 1000 = 19940.317 mm*px`.
- Sampled depth frames show the published depth image is internally consistent and valid over the full frame, so the problem is not a missing or malformed depth topic.
- At a representative obstacle pixel `(329,198)`, the published depth is around `4.45m` in later frames and the local 21x21 ROI median is almost identical, which means the bias is not a single noisy pixel.
- The same analysis on the early frame sequence shows stable object depths around `3.1m` to `3.2m` in the same scene region, which is compatible with a global scale bias rather than a fixed offset.
- A purely additive `depth_offset_mm` would not explain similar percentage error at both 3m and 4m; a multiplicative correction on disparity or depth is the better first fix.
- Most likely cause: the raw model disparity is about 10% low, or the effective `fx*baseline` used by inference is slightly too large somewhere in the live run. The bag CameraInfo itself looks correct, so the residual bias is more likely model/postprocess/domain related than bag calibration related.
- Important implementation risk: `StereoNetNode::inference()` rescales BGR input to model input size with `cv::resize`, so if the model was trained on a different aspect ratio, that can shift disparity scale even when CameraInfo is correct.
