# Reference Visual Mode Design

## Goal

Add a switchable reference-style visualization mode to `hobot_stereonet` so the online/web `stereonet_visual` output can align with the existing `hobot_stereonet_offline` reference image style without removing the current rendering behavior.

## Scope

In scope:
- Add a ROS parameter that enables reference-style visualization.
- Keep the current visualization as the default.
- When enabled, render the bottom panel from depth instead of the existing default disparity display.
- Use fixed inverse-depth color mapping comparable to `hobot_stereonet_offline`.
- Use ROI median depth for grid labels.
- Preserve the existing topic and web pipeline.

Out of scope:
- Changing model inference or postprocess.
- Changing ROS topics, codec, websocket, or launch interfaces beyond the new parameter.
- Reworking camera calibration or depth conversion.

## Current Behavior

`StereoNetNode::pub_visual_image()` builds a two-panel image:
- top: left camera image
- bottom: pseudo-color display from disparity or depth depending on `render_type_`

Default launch parameters use `render_type = 0`, so the bottom panel is a linear disparity visualization. Filtering and invalid-pixel black masking only run when `render_type_ > 0`, which makes the default web image much denser and smoother than the offline reference image.

Grid labels currently use either point sampling or region mean depending on `depth_type`.

## Proposed Behavior

Add a boolean parameter:

```text
reference_visual_mode: false
```

When false, keep existing behavior.

When true:
1. Build the top panel from the left BGR image as before.
2. Build the bottom panel from `model_depth_img` / the depth image used by visualization.
3. Convert depth from millimeters to meters.
4. Clamp valid depth to `0.35m..6.0m`.
5. Map depth with inverse-depth normalization:
   - near depth → high intensity / warm color
   - far depth → low intensity / cool color
6. Apply OpenCV `COLORMAP_JET`.
7. Set invalid depth to black:
   - zero depth
   - non-finite values where applicable
   - depth beyond the invalid threshold / max render depth
8. Draw the same reference-style grid and labels on both panels:
   - 6 columns x 5 rows
   - vertical separators for columns 1..5
   - horizontal separators for rows 1..4
   - labels for columns 1..5 and rows 0..4
   - label value = median valid depth inside the ROI
   - fallback value by row when the ROI has no valid depth

## Implementation Shape

Add small helpers near the existing visualization helpers in `stereonet_component.cpp`:

- `fallback_reference_depth_for_y(int y, int rows)`
- `median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi)`
- `visualize_reference_depth(const cv::Mat& depth_mm, cv::Size output_size)`
- `draw_reference_depth_grid(cv::Mat& image, const cv::Mat& depth_mm)`

Add a member parameter, likely in the node class:

- `bool reference_visual_mode_ = false;`

Declare/read it with the existing parameters.

In `pub_visual_image()`:
- Keep old logic under `if (!reference_visual_mode_)`.
- Use the new reference renderer under `if (reference_visual_mode_)`.

## Data Flow

```text
stereo image
  -> split left/right
  -> model inference produces disparity points
  -> convert_depth() produces depth in millimeters
  -> pub_visual_image()
      -> normal mode: existing render_type flow
      -> reference mode: fixed depth-to-color flow + median ROI labels
  -> publish ~/stereonet_visual
  -> hobot_codec encodes JPEG
  -> websocket displays the same topic
```

## Error Handling

- If the depth image is empty or has the wrong size, create a black bottom panel and draw row-based fallback labels instead of crashing.
- Treat depth `0` as invalid.
- Avoid indexing outside image bounds by intersecting ROIs with image bounds.
- If `model_depth_img` dimensions differ from the displayed image, resize depth to the displayed image size before visualization and label sampling.

## Testing and Verification

Preferred checks:
1. Build `hobot_stereonet` or the smallest available target that compiles `stereonet_component.cpp`.
2. Run existing tests if present.
3. Confirm default parameter value keeps old behavior path available.
4. Confirm enabling `reference_visual_mode` uses depth-based fixed-range rendering and ROI median labels.

If full ROS2/board build dependencies are unavailable locally, report the exact build blocker and perform static code review plus targeted compile checks where possible.
