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
