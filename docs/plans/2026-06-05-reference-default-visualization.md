# Reference Default Visualization Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Make the default StereoNet visual output match the reference-style top/bottom image: top is the left camera image, bottom is a depth-based JET render with stable ROI-median distance labels.

**Architecture:** Add a small pure OpenCV visualization module for reference-style depth rendering and grid labeling, then call it from `StereoNetNode::pub_visual_image()` as the default path. Keep model inference, disparity postprocess, depth conversion, ROS2 topics, and web transport unchanged.

**Tech Stack:** C++17, OpenCV, ROS2 Humble `rclcpp`, `cv_bridge`, `ament_cmake`, optional GoogleTest/CTest for helper-level tests.

---

## Context

The existing root code currently renders the bottom visualization panel from disparity by default in `src/stereonet_component.cpp`. The reference-style behavior exists in the local worktree `.worktrees/reference-visual-mode`, but it is not integrated into the root project.

Primary files to inspect before implementing:

- `src/stereonet_component.cpp:183-445` — current visual image publishing and save-image path.
- `src/stereonet_component.cpp:873-926` — `convert_depth()` creates `model_depth_img` and `depth_img`.
- `include/stereonet_component.h:201-215` — visualization-related member fields.
- `.worktrees/reference-visual-mode/src/reference_visualization.cpp` — reference helper implementation.
- `.worktrees/reference-visual-mode/include/reference_visualization.h` — reference helper API.
- `.worktrees/reference-visual-mode/CMakeLists.txt:92-125` — how the helper was added to build targets.

## Constraints

- Do not change ROS2 topic names, message types, or launch topology.
- Do not change `StereonetProcess::stereonet_inference()` or model postprocess unless a later verified root cause requires it.
- Do not change camera calibration or the depth equation in `convert_depth()`.
- Do not mutate `pub_raw_data.model_depth_img` just to resize it for visualization.
- Keep the final published visualization encoding as `bgr8`.

## Task 1: Add Reference Visualization API and Tests

**Files:**
- Create: `include/reference_visualization.h`
- Create: `src/reference_visualization.cpp`
- Create: `test/test_reference_visualization.cpp`
- Modify later: `CMakeLists.txt`

**Step 1: Write the failing helper tests**

Create `test/test_reference_visualization.cpp` with tests for helper behavior. Use GoogleTest if available in the ROS2 environment.

```cpp
#include "reference_visualization.h"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

namespace stereonet::reference_visualization {
namespace {

TEST(ReferenceVisualizationTest, MedianDepthIgnoresInvalidValues) {
  cv::Mat depth(2, 3, CV_16UC1);
  depth.at<uint16_t>(0, 0) = 0;
  depth.at<uint16_t>(0, 1) = 1000;
  depth.at<uint16_t>(0, 2) = 65535;
  depth.at<uint16_t>(1, 0) = 3000;
  depth.at<uint16_t>(1, 1) = 2000;
  depth.at<uint16_t>(1, 2) = 4000;

  const float median = median_depth_in_roi_meters(depth, cv::Rect(0, 0, 3, 2));

  EXPECT_FLOAT_EQ(median, 3000.0F / 1000.0F);
}

TEST(ReferenceVisualizationTest, EmptyRoiUsesFallbackDepth) {
  cv::Mat depth(2, 2, CV_16UC1, cv::Scalar(0));

  const float fallback = median_depth_in_roi_meters(depth, cv::Rect(0, 1, 2, 1));

  EXPECT_GT(fallback, kMinVisualDepthMeters);
  EXPECT_LE(fallback, kMaxVisualDepthMeters);
}

TEST(ReferenceVisualizationTest, VisualizeDepthReturnsBgrImageAtRequestedSize) {
  cv::Mat depth(1, 2, CV_16UC1);
  depth.at<uint16_t>(0, 0) = 500;
  depth.at<uint16_t>(0, 1) = 5000;

  const cv::Mat visual = visualize_depth(depth, cv::Size(4, 2));

  ASSERT_EQ(visual.rows, 2);
  ASSERT_EQ(visual.cols, 4);
  EXPECT_EQ(visual.type(), CV_8UC3);
}

TEST(ReferenceVisualizationTest, InvalidDepthIsRenderedBlack) {
  cv::Mat depth(1, 1, CV_16UC1, cv::Scalar(0));

  const cv::Mat visual = visualize_depth(depth, cv::Size(1, 1));

  ASSERT_EQ(visual.type(), CV_8UC3);
  EXPECT_EQ(visual.at<cv::Vec3b>(0, 0), cv::Vec3b(0, 0, 0));
}

}  // namespace
}  // namespace stereonet::reference_visualization
```

**Step 2: Add CMake test target and run to verify RED**

Modify `CMakeLists.txt` temporarily enough to add a test target, but do not create the implementation yet.

Expected CMake additions inside `if(BUILD_TESTING)`:

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_reference_visualization
      test/test_reference_visualization.cpp
      src/reference_visualization.cpp
    )
    target_include_directories(test_reference_visualization PRIVATE
      ${PROJECT_SOURCE_DIR}/include
      ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(test_reference_visualization ${OpenCV_LIBRARIES})
  endif()
endif()
```

Run from the ROS2 workspace root if available:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --cmake-args -DBUILD_TESTING=ON --event-handlers console_direct+
```

Expected RED result before implementation: compilation fails because `reference_visualization.h` / functions are missing.

If the package name differs in the active workspace, use:

```bash
colcon list | grep stereonet
```

and build the listed package name.

**Step 3: Implement the minimal helper header**

Create `include/reference_visualization.h`:

```cpp
#ifndef STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_
#define STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_

#include <cstdint>
#include <string>

#include <opencv2/core.hpp>

namespace stereonet {
namespace reference_visualization {

constexpr float kMinVisualDepthMeters = 0.35F;
constexpr float kMaxVisualDepthMeters = 6.0F;
constexpr uint16_t kInvalidDepthMillimeters = 65535U;

float fallback_depth_for_y(int y, int rows);
float median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi);
cv::Mat visualize_depth(const cv::Mat& depth_mm, const cv::Size& output_size);
double fit_label_font_scale(const std::string& label, const cv::Size& cell_size, int thickness);
void draw_depth_grid(cv::Mat& image, const cv::Mat& depth_mm);

}  // namespace reference_visualization
}  // namespace stereonet

#endif  // STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_
```

**Step 4: Implement the minimal helper source**

Create `src/reference_visualization.cpp`:

```cpp
#include "reference_visualization.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace stereonet {
namespace reference_visualization {

namespace {

bool is_valid_depth(uint16_t depth) {
  return depth > 0 && depth != kInvalidDepthMillimeters;
}

uint8_t depth_to_inverse_normalized(float depth_meters) {
  const float clamped = std::clamp(depth_meters, kMinVisualDepthMeters, kMaxVisualDepthMeters);
  const float inverse = (kMaxVisualDepthMeters - clamped) /
                        (kMaxVisualDepthMeters - kMinVisualDepthMeters);
  return static_cast<uint8_t>(std::round(inverse * 255.0F));
}

}  // namespace

float fallback_depth_for_y(int y, int rows) {
  const int denom = std::max(1, rows - 1);
  const float t = static_cast<float>(std::clamp(y, 0, std::max(0, rows - 1))) /
                  static_cast<float>(denom);
  return kMaxVisualDepthMeters - t * (kMaxVisualDepthMeters - kMinVisualDepthMeters);
}

float median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi) {
  const int fallback_rows = std::max(1, roi.y + roi.height);
  if (depth_mm.empty() || depth_mm.type() != CV_16UC1) {
    return fallback_depth_for_y(roi.y + roi.height / 2, fallback_rows);
  }

  const cv::Rect image_bounds(0, 0, depth_mm.cols, depth_mm.rows);
  const cv::Rect clipped_roi = roi & image_bounds;
  std::vector<float> values;
  values.reserve(static_cast<size_t>(std::max(0, clipped_roi.area())));

  for (int y = clipped_roi.y; y < clipped_roi.y + clipped_roi.height; ++y) {
    const uint16_t* row = depth_mm.ptr<uint16_t>(y);
    for (int x = clipped_roi.x; x < clipped_roi.x + clipped_roi.width; ++x) {
      const uint16_t value = row[x];
      if (is_valid_depth(value)) {
        values.push_back(static_cast<float>(value) / 1000.0F);
      }
    }
  }

  if (values.empty()) {
    return fallback_depth_for_y(roi.y + roi.height / 2, std::max(fallback_rows, depth_mm.rows));
  }

  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

cv::Mat visualize_depth(const cv::Mat& depth_mm, const cv::Size& output_size) {
  if (output_size.empty()) {
    return cv::Mat();
  }

  cv::Mat resized_depth;
  if (!depth_mm.empty() && depth_mm.type() == CV_16UC1) {
    if (depth_mm.size() == output_size) {
      resized_depth = depth_mm;
    } else {
      cv::resize(depth_mm, resized_depth, output_size, 0, 0, cv::INTER_NEAREST);
    }
  }

  cv::Mat normalized(output_size, CV_8UC1, cv::Scalar(0));
  cv::Mat valid_mask(output_size, CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < output_size.height; ++y) {
    const uint16_t* depth_row = resized_depth.empty() ? nullptr : resized_depth.ptr<uint16_t>(y);
    uint8_t* normalized_row = normalized.ptr<uint8_t>(y);
    uint8_t* mask_row = valid_mask.ptr<uint8_t>(y);
    for (int x = 0; x < output_size.width; ++x) {
      if (depth_row == nullptr || !is_valid_depth(depth_row[x])) {
        continue;
      }
      const float depth_meters = static_cast<float>(depth_row[x]) / 1000.0F;
      normalized_row[x] = depth_to_inverse_normalized(depth_meters);
      mask_row[x] = 255;
    }
  }

  cv::Mat color;
  cv::applyColorMap(normalized, color, cv::COLORMAP_JET);
  color.setTo(cv::Scalar(0, 0, 0), valid_mask == 0);
  return color;
}

double fit_label_font_scale(const std::string& label, const cv::Size& cell_size, int thickness) {
  constexpr double kMaxFontScale = 0.8;
  constexpr double kMinFontScale = 0.35;
  constexpr int kHorizontalPadding = 10;
  constexpr int kVerticalPadding = 8;

  int baseline = 0;
  const cv::Size unit_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX,
                                             1.0, thickness, &baseline);
  if (unit_size.width <= 0 || unit_size.height <= 0) {
    return kMinFontScale;
  }

  const double width_scale = static_cast<double>(std::max(1, cell_size.width - kHorizontalPadding)) /
                             static_cast<double>(unit_size.width);
  const double height_scale = static_cast<double>(std::max(1, cell_size.height / 2 - kVerticalPadding)) /
                              static_cast<double>(unit_size.height + baseline);
  return std::clamp(std::min({kMaxFontScale, width_scale, height_scale}),
                    kMinFontScale, kMaxFontScale);
}

void draw_depth_grid(cv::Mat& image, const cv::Mat& depth_mm) {
  if (image.empty()) {
    return;
  }

  cv::Mat label_depth = depth_mm;
  if (!depth_mm.empty() && depth_mm.type() == CV_16UC1 && depth_mm.size() != image.size()) {
    cv::resize(depth_mm, label_depth, image.size(), 0, 0, cv::INTER_NEAREST);
  }

  constexpr int kGridCols = 6;
  constexpr int kGridRows = 5;
  const cv::Scalar grid_color(235, 235, 235);
  const int thickness = std::max(1, std::min(image.cols, image.rows) / 260);

  for (int col = 1; col < kGridCols; ++col) {
    const int x = image.cols * col / kGridCols;
    cv::line(image, cv::Point(x, 0), cv::Point(x, image.rows - 1), grid_color, thickness);
  }
  for (int row = 1; row < kGridRows; ++row) {
    const int y = image.rows * row / kGridRows;
    cv::line(image, cv::Point(0, y), cv::Point(image.cols - 1, y), grid_color, thickness);
  }

  for (int row = 0; row < kGridRows; ++row) {
    for (int col = 1; col < kGridCols; ++col) {
      const int x0 = image.cols * col / kGridCols;
      const int x1 = image.cols * (col + 1) / kGridCols;
      const int y0 = image.rows * row / kGridRows;
      const int y1 = image.rows * (row + 1) / kGridRows;
      const cv::Rect roi(x0, y0, std::max(1, x1 - x0), std::max(1, y1 - y0));
      const float distance = median_depth_in_roi_meters(label_depth, roi);
      const std::string label = cv::format("%.2fm", distance);
      const cv::Size cell_size(std::max(1, x1 - x0), std::max(1, y1 - y0));
      const double font_scale = fit_label_font_scale(label, cell_size, thickness + 1);
      int baseline = 0;
      const cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX,
                                                 font_scale, thickness + 1, &baseline);
      const cv::Point origin(x0 + std::max(3, (cell_size.width - text_size.width) / 2),
                             y0 + std::max(text_size.height + 2,
                                           (cell_size.height + text_size.height) / 2));
      cv::putText(image, label, origin + cv::Point(1, 1), cv::FONT_HERSHEY_SIMPLEX,
                  font_scale, cv::Scalar(40, 40, 40), thickness + 2, cv::LINE_AA);
      cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX,
                  font_scale, cv::Scalar(255, 255, 255), thickness + 1, cv::LINE_AA);
    }
  }
}

}  // namespace reference_visualization
}  // namespace stereonet
```

**Step 5: Run helper tests to verify GREEN**

Run:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --cmake-args -DBUILD_TESTING=ON --event-handlers console_direct+
ctest --test-dir build/hobot_stereonet_new --output-on-failure -R test_reference_visualization
```

Expected: tests pass.

If `ament_cmake_gtest` is not installed, record the blocker and continue with compile/build verification after implementation.

**Step 6: Commit optional checkpoint**

Only commit if the user explicitly requested commits. Otherwise skip and report that files are uncommitted.

```bash
git add include/reference_visualization.h src/reference_visualization.cpp test/test_reference_visualization.cpp CMakeLists.txt
git commit -m "test: add reference visualization helper coverage"
```

## Task 2: Add Helper Module to Production Build

**Files:**
- Modify: `CMakeLists.txt:92-129`

**Step 1: Write the expected build failure check**

Before editing CMake, try building after helper files exist but before source target integration.

Run:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --event-handlers console_direct+
```

Expected failure after `stereonet_component.cpp` includes the helper later: undefined reference or missing compilation unit if helper source is not linked.

**Step 2: Add `src/reference_visualization.cpp` to both main targets**

Modify `CMakeLists.txt` so both `stereonet_model_node` and `stereonet_model` compile the helper source.

Expected target source lists:

```cmake
add_executable(
        stereonet_model_node
        src/stereonet_component.cpp
        src/stereonet_process.cpp
        src/image_conversion.cpp
        src/reference_visualization.cpp
        src/node.cpp
)
```

```cmake
add_library(stereonet_model SHARED
        src/stereonet_component.cpp
        src/stereonet_process.cpp
        src/image_conversion.cpp
        src/reference_visualization.cpp
        )
```

If using `${PROJECT_SOURCE_DIR}` paths is already desired for consistency, follow the existing root file style unless the project has already switched to absolute project-source paths.

**Step 3: Ensure C++17 is set**

`src/reference_visualization.cpp` uses `std::clamp`, available in C++17. Add near the top if missing:

```cmake
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
```

**Step 4: Run build**

Run:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --event-handlers console_direct+
```

Expected: no missing-source/linker errors from `reference_visualization.cpp`.

**Step 5: Commit optional checkpoint**

Only commit if explicitly requested.

```bash
git add CMakeLists.txt
git commit -m "build: compile reference visualization helper"
```

## Task 3: Make Reference Depth Rendering the Default Visual Path

**Files:**
- Modify: `src/stereonet_component.cpp:7-8`
- Modify: `src/stereonet_component.cpp:183-385`

**Step 1: Write or update a behavioral test if feasible**

A direct unit test for `StereoNetNode::pub_visual_image()` is hard because constructing the node starts DNN/ROS resources. Do not add test-only production hooks. Instead, rely on the helper tests from Task 1 and keep this task minimal.

Manual behavior target:

- The bottom panel comes from depth, not disparity.
- `visual_img.rows == bgr_image.rows * 2`.
- `visual_img.cols == bgr_image.cols`.
- The published/saved visual remains BGR.

**Step 2: Include the helper header**

At the top of `src/stereonet_component.cpp`, add:

```cpp
#include "reference_visualization.h"
```

near the other project includes.

**Step 3: Replace the default rendering block**

In `StereoNetNode::pub_visual_image()`, after `bgr_image.copyTo(...)`, replace the default bottom-panel construction and grid drawing with reference helper calls.

Target shape:

```cpp
  cv::Mat visual_img(bgr_image.rows * 2, bgr_image.cols, CV_8UC3);
  bgr_image.copyTo(visual_img(cv::Rect(0, 0, bgr_image.cols, bgr_image.rows)));

  cv::Mat depth_for_visual = depth_img.empty() ? pub_raw_data.depth_img : depth_img;
  if (!depth_for_visual.empty() && depth_for_visual.size() != bgr_image.size()) {
    cv::resize(depth_for_visual, depth_for_visual, bgr_image.size(), 0, 0, cv::INTER_NEAREST);
  }

  cv::Mat bottom_panel = reference_visualization::visualize_depth(depth_for_visual, bgr_image.size());
  bottom_panel.copyTo(visual_img(cv::Rect(0, bgr_image.rows, bgr_image.cols, bgr_image.rows)));

  cv::Mat top_roi = visual_img(cv::Rect(0, 0, bgr_image.cols, bgr_image.rows));
  cv::Mat bottom_roi = visual_img(cv::Rect(0, bgr_image.rows, bgr_image.cols, bgr_image.rows));
  reference_visualization::draw_depth_grid(top_roi, depth_for_visual);
  reference_visualization::draw_depth_grid(bottom_roi, depth_for_visual);
```

Important details:

- This deliberately uses a local `cv::Mat depth_for_visual`; do not assign resized data back to `pub_raw_data.model_depth_img`.
- If `depth_for_visual` is empty or wrong type, the helper should render a black/fallback panel and safe labels.
- Keep `cv::Mat disp_mat(...)` only if needed later for `save_image_all_` writing of `disp.pfm`. If the old visual render block is removed, create `disp_mat` near the save block or keep it before rendering.

**Step 4: Preserve `depth_compare` behavior**

Leave the existing `if (depth_compare) { ... cv::hconcat(...) }` block after reference rendering.

**Step 5: Preserve save-image outputs**

The save block currently writes:

```cpp
cv::imwrite(disp_path, disp_mat);
cv::imwrite(depth_path, depth_img);
cv::imwrite(visual_path, visual_img);
```

Ensure `disp_mat` is still in scope for this block. If the old rendering block is deleted, define it once near the top:

```cpp
  cv::Mat disp_mat(bgr_image.rows, bgr_image.cols, CV_32FC1, const_cast<float *>(points.data()));
```

If `points.size()` may be smaller than `bgr_image.rows * bgr_image.cols`, guard before constructing `disp_mat` and skip only the disparity save rather than crashing. Minimal safe shape:

```cpp
  cv::Mat disp_mat;
  if (points.size() == static_cast<size_t>(bgr_image.rows * bgr_image.cols)) {
    disp_mat = cv::Mat(bgr_image.rows, bgr_image.cols, CV_32FC1, const_cast<float *>(points.data()));
  }
```

and in the save block:

```cpp
if (!disp_mat.empty()) {
  cv::imwrite(disp_path, disp_mat);
}
```

**Step 6: Run build**

Run:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --event-handlers console_direct+
```

Expected: compile succeeds, or failure is unrelated missing board/ROS dependency that must be recorded exactly.

**Step 7: Commit optional checkpoint**

Only commit if explicitly requested.

```bash
git add src/stereonet_component.cpp
git commit -m "fix: use reference depth visualization by default"
```

## Task 4: Clean Up Old Rendering Logic Without Over-Refactoring

**Files:**
- Modify: `src/stereonet_component.cpp:92-181`
- Modify: `src/stereonet_component.cpp:201-385`
- Optionally modify: `include/stereonet_component.h:201-212`

**Step 1: Decide what old code stays**

Keep helper functions only if still used:

- `compute_percentile`
- `custom_normalize`
- `mark_zero_positions`

After default reference rendering, these may become dead code if no legacy fallback remains.

**Step 2: Remove dead helpers if unused**

Use grep before deleting:

```bash
grep -R "compute_percentile\|custom_normalize\|mark_zero_positions" -n src include
```

If only the old removed render block used them, delete them from `src/stereonet_component.cpp`.

**Step 3: Keep member config until confirmed unused**

Do not immediately remove fields like `render_type_`, `render_need_filter_`, `render_max_depth_`, `depth_need_filter_`, `visual_alpha_`, and `visual_beta_` if they are still declared/read as ROS params. Removing parameters can be a compatibility break. They can remain unused for this fix.

**Step 4: Run build**

Run:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --event-handlers console_direct+
```

Expected: no compile errors from removed helpers.

**Step 5: Commit optional checkpoint**

Only commit if explicitly requested.

```bash
git add src/stereonet_component.cpp include/stereonet_component.h
git commit -m "refactor: remove unused legacy visualization helpers"
```

## Task 5: Verify Runtime-Oriented Behavior

**Files:**
- No production code changes unless verification finds a bug.

**Step 1: Run tests**

```bash
source /opt/ros/humble/setup.bash
ctest --test-dir build/hobot_stereonet_new --output-on-failure
```

Expected: helper tests pass if test target is available.

**Step 2: Run package build**

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new --event-handlers console_direct+
```

Expected: build passes. If it fails because local machine lacks Horizon/PCL/ROS dependencies, record the exact missing dependency and command output.

**Step 3: Optional offline/sample manual check**

If the board/runtime environment is available, run the existing launch flow with local images and inspect the saved or web visual output.

Example command from README, adjusted to the active environment:

```bash
source /opt/ros/humble/setup.bash
ros2 launch hobot_stereonet stereonet_model_web_visual.launch.py \
  need_rectify:="False" use_local_image:="True" local_image_path:=$(pwd)/data/ \
  camera_fx:=505.044342 camera_fy:=505.044342 camera_cx:=605.167053 camera_cy:=378.247009 base_line:=0.069046
```

Expected visual behavior:

- Top panel is the left image.
- Bottom panel is depth color rendering.
- Invalid depth regions are black.
- Grid labels appear on both panels.
- Labels are stable ROI values, not noisy point samples.

**Step 4: Run code review agents**

After code changes, invoke C++ review:

- Use `cpp-review` skill if available, or `cpp-reviewer` agent.
- Also use `code-reviewer` because project rules require review after modifications.

Expected: no CRITICAL/HIGH findings. Fix any CRITICAL/HIGH issues before completion.

**Step 5: Final verification summary**

Report:

- Files changed.
- Tests/build commands run.
- Whether each passed or the exact blocker.
- Whether output behavior was manually checked on a board/runtime.
- Any remaining limitations.

## Rollback Plan

If the reference rendering causes unexpected runtime issues:

1. Revert `src/stereonet_component.cpp` changes that call `reference_visualization`.
2. Leave `reference_visualization` helper files if tests are useful, or remove them if unused.
3. Remove `src/reference_visualization.cpp` from CMake targets if helper files are removed.
4. Rebuild with `colcon build --packages-select hobot_stereonet_new`.

## Completion Criteria

- Default `pub_visual_image()` uses depth-based reference rendering.
- Published visual image remains top/bottom BGR concatenation.
- Invalid depth renders black.
- Grid labels use ROI median depth.
- Build/test verification has been run or exact environment blockers are documented.
- C++ code review has no unresolved CRITICAL/HIGH findings.
