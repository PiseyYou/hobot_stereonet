# Default Reference-Style StereoNet Visualization Design

## Goal

Fix the current StereoNet visualization so the default output matches the reference-style result: the final image remains a vertical concatenation of the left camera image and a rendered depth panel, but the bottom panel uses depth-based visualization instead of the current default raw-disparity rendering.

The fix focuses on the image-processing flow from incoming stereo pair to final top/bottom visualization. ROS2 topic names and message interfaces are not part of the change.

## Current Behavior

`StereoNetNode::pub_visual_image()` currently builds a two-panel BGR image:

1. top panel: left camera image
2. bottom panel: pseudo-color output from `points` disparity when `render_type_ == 0`

The default path has several mismatches with the reference result:

- It renders raw disparity, not depth.
- Invalid/speckle masking only runs when `render_type_ > 0`, so the default path does not consistently black out invalid depth regions.
- Distance labels default to single-point samples, which are noisy and can differ greatly from region-level reference labels.
- The grid loop is based on six steps in both x and y, while the reference style is effectively 6 columns by 5 rows with labels in columns 1..5.

## Desired Behavior

Default visualization should become reference-style:

1. Keep the top panel as the left BGR image.
2. Render the bottom panel from the millimeter depth image produced by `convert_depth()`.
3. Use a fixed near/far visual range of `0.35m..6.0m`.
4. Map depth with inverse-depth normalization, so nearer pixels receive warmer/high-intensity JET colors and farther pixels receive cooler/low-intensity colors.
5. Render invalid pixels as black.
6. Draw the same reference-style grid and distance labels on both panels.
7. Use ROI median depth for labels, not single-point depth.

## Implementation Shape

Add a small pure OpenCV visualization module:

- `include/reference_visualization.h`
- `src/reference_visualization.cpp`

The module should provide:

- `float fallback_depth_for_y(int y, int rows)`
- `float median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi)`
- `cv::Mat visualize_depth(const cv::Mat& depth_mm, const cv::Size& output_size)`
- `double fit_label_font_scale(const std::string& label, const cv::Size& cell_size, int thickness)`
- `void draw_depth_grid(cv::Mat& image, const cv::Mat& depth_mm)`

`StereoNetNode::pub_visual_image()` should call these helpers by default:

1. Convert the input left image to BGR if needed.
2. Allocate `visual_img` with two vertical panels.
3. Copy the left BGR image into the top panel.
4. Choose the best available depth image:
   - prefer `pub_raw_data.model_depth_img` for model-size display alignment
   - fallback to `pub_raw_data.depth_img` if model depth is empty
5. Resize depth with `cv::INTER_NEAREST` when it differs from the displayed panel size.
6. Render the bottom panel from depth.
7. Draw the reference grid on both panels.
8. Preserve existing `depth_compare` behavior after the new default rendering.

The old disparity/percentile visualization code may remain as a private fallback/helper for future debugging, but it should not be the default behavior.

## Data Flow

```text
combined stereo image
  -> split into left/right images
  -> optional rectification
  -> resize/pack model input
  -> model inference produces disparity points
  -> convert_depth() produces CV_16UC1 depth in millimeters
  -> pub_visual_image()
      -> top panel: left BGR image
      -> bottom panel: reference-style depth render
      -> draw ROI-median distance grid on both panels
  -> publish bgr8 vertical concatenation
```

## Error Handling

- If the depth image is empty or has the wrong type, render a black/fallback bottom panel rather than crashing.
- Treat `0` and `65535` depth as invalid.
- Clip all ROIs to image bounds before sampling.
- If a ROI has no valid depth, use a row-based fallback value.
- Avoid divide-by-zero in normalization and font sizing.
- Avoid mutating `pub_raw_data.model_depth_img` while preparing visualization-only resized copies.

## Testing and Verification

Preferred verification:

1. Add focused tests for the pure OpenCV visualization helpers where the local build environment allows it.
2. Verify invalid depth maps to black.
3. Verify ROI median ignores invalid depth.
4. Verify depth image resizing is safe and uses nearest-neighbor sampling.
5. Build the ROS2 package or the smallest target available in the environment.
6. Run C++ review after implementation.

If full ROS2/Horizon/PCL dependencies are not available locally, report the exact blocker and perform static checks plus helper-level compile/test checks where possible.

## Non-Goals

- Do not change ROS2 topic names, message types, launch topology, or web transport.
- Do not change model inference or DNN postprocess unless later evidence shows a separate root cause there.
- Do not change camera calibration or depth conversion constants in this fix.
