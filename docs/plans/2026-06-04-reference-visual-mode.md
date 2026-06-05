# Reference Visual Mode Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add a switchable `reference_visual_mode` to `hobot_stereonet` so `/StereoNetNode/stereonet_visual` can render depth, grid, and distance labels using the same semantics as the offline reference-style image.

**Architecture:** Extract the reference-style depth visualization into small OpenCV-only helpers, cover them with focused tests, then call those helpers from `StereoNetNode::pub_visual_image()` only when the new parameter is enabled. Keep existing rendering behavior as the default path.

**Tech Stack:** C++17, OpenCV, ROS2 rclcpp, CMake/ament_cmake, simple C++ test executable run through CTest when available.

---

## Task 1: Add test target for reference visualization helpers

**Files:**
- Modify: `hobot_stereonet/CMakeLists.txt`
- Create: `hobot_stereonet/tests/reference_visualization_test.cpp`
- Create: `hobot_stereonet/include/reference_visualization.h`
- Create: `hobot_stereonet/src/reference_visualization.cpp`

**Step 1: Create the helper header shell**

Create `hobot_stereonet/include/reference_visualization.h` with declarations only:

```cpp
#ifndef STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_
#define STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_

#include <opencv2/opencv.hpp>

namespace stereonet {
namespace reference_visualization {

constexpr float kMinVisualDepthMeters = 0.35F;
constexpr float kMaxVisualDepthMeters = 6.0F;
constexpr uint16_t kInvalidDepthMillimeters = 99000;

float fallback_depth_for_y(int y, int rows);
float median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi);
cv::Mat visualize_depth(const cv::Mat& depth_mm, const cv::Size& output_size);
void draw_depth_grid(cv::Mat& image, const cv::Mat& depth_mm);

}  // namespace reference_visualization
}  // namespace stereonet

#endif  // STEREONET_MODEL_INCLUDE_REFERENCE_VISUALIZATION_H_
```

**Step 2: Create an empty implementation file**

Create `hobot_stereonet/src/reference_visualization.cpp` with only includes and namespaces. Do not implement the functions yet.

**Step 3: Write failing tests**

Create `hobot_stereonet/tests/reference_visualization_test.cpp`:

```cpp
#include "reference_visualization.h"

#include <cstdlib>
#include <iostream>

#include <opencv2/opencv.hpp>

namespace {

void expect_true(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAILED: " << message << std::endl;
    std::exit(1);
  }
}

void expect_near(float actual, float expected, float tolerance, const char* message) {
  if (std::abs(actual - expected) > tolerance) {
    std::cerr << "FAILED: " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
    std::exit(1);
  }
}

void test_median_depth_ignores_invalid_values() {
  cv::Mat depth_mm(2, 3, CV_16UC1);
  depth_mm.at<uint16_t>(0, 0) = 0;
  depth_mm.at<uint16_t>(0, 1) = 700;
  depth_mm.at<uint16_t>(0, 2) = 900;
  depth_mm.at<uint16_t>(1, 0) = 99000;
  depth_mm.at<uint16_t>(1, 1) = 1100;
  depth_mm.at<uint16_t>(1, 2) = 1300;

  const float median = stereonet::reference_visualization::median_depth_in_roi_meters(
      depth_mm, cv::Rect(0, 0, 3, 2));

  expect_near(median, 1.1F, 0.001F, "median depth ignores zero and invalid values");
}

void test_median_depth_falls_back_when_roi_has_no_valid_values() {
  cv::Mat depth_mm(10, 10, CV_16UC1, cv::Scalar(0));

  const float median = stereonet::reference_visualization::median_depth_in_roi_meters(
      depth_mm, cv::Rect(0, 5, 10, 2));

  expect_near(median, stereonet::reference_visualization::fallback_depth_for_y(6, 10),
              0.001F, "empty ROI falls back by row");
}

void test_visualize_depth_sets_invalid_pixels_black() {
  cv::Mat depth_mm(1, 3, CV_16UC1);
  depth_mm.at<uint16_t>(0, 0) = 0;
  depth_mm.at<uint16_t>(0, 1) = 350;
  depth_mm.at<uint16_t>(0, 2) = 99000;

  const cv::Mat color = stereonet::reference_visualization::visualize_depth(
      depth_mm, depth_mm.size());

  expect_true(color.type() == CV_8UC3, "visualized depth is BGR");
  expect_true(color.at<cv::Vec3b>(0, 0) == cv::Vec3b(0, 0, 0), "zero depth is black");
  expect_true(color.at<cv::Vec3b>(0, 2) == cv::Vec3b(0, 0, 0), "invalid sentinel is black");
  expect_true(color.at<cv::Vec3b>(0, 1) != cv::Vec3b(0, 0, 0), "valid near depth is colored");
}

void test_draw_depth_grid_adds_reference_labels_and_lines() {
  cv::Mat image(100, 120, CV_8UC3, cv::Scalar(10, 10, 10));
  cv::Mat depth_mm(100, 120, CV_16UC1, cv::Scalar(700));

  stereonet::reference_visualization::draw_depth_grid(image, depth_mm);

  expect_true(image.at<cv::Vec3b>(20, 20) != cv::Vec3b(10, 10, 10),
              "reference grid/labels modify the image");
}

}  // namespace

int main() {
  test_median_depth_ignores_invalid_values();
  test_median_depth_falls_back_when_roi_has_no_valid_values();
  test_visualize_depth_sets_invalid_pixels_black();
  test_draw_depth_grid_adds_reference_labels_and_lines();
  return 0;
}
```

**Step 4: Wire the failing test target**

In `hobot_stereonet/CMakeLists.txt`, add the new implementation file to both `stereonet_model_node` and `stereonet_model`, and add a test executable under `if(BUILD_TESTING)`:

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  add_executable(reference_visualization_test
    tests/reference_visualization_test.cpp
    src/reference_visualization.cpp
  )
  target_include_directories(reference_visualization_test PRIVATE include)
  target_link_libraries(reference_visualization_test ${OpenCV_LIBRARIES})
  add_test(NAME reference_visualization_test COMMAND reference_visualization_test)
endif()
```

If `add_test` is unavailable because CTest is not included by ament in this package, add `include(CTest)` before the test block.

**Step 5: Run the test and verify RED**

Run from `hobot_stereonet`:

```bash
cmake --build build --target reference_visualization_test
ctest --test-dir build -R reference_visualization_test --output-on-failure
```

Expected: build or link fails because helper functions are declared but not implemented. This is the RED state.

---

## Task 2: Implement reference visualization helpers

**Files:**
- Modify: `hobot_stereonet/src/reference_visualization.cpp`

**Step 1: Implement helpers minimally**

Implement the functions with the same semantics as `hobot_stereonet_offline/src/offline_batch.cpp` but using `CV_16UC1` millimeter depth input:

```cpp
#include "reference_visualization.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace stereonet {
namespace reference_visualization {

float fallback_depth_for_y(int y, int rows) {
  const int denom = std::max(1, rows - 1);
  const float t = static_cast<float>(std::clamp(y, 0, std::max(0, rows - 1))) /
                  static_cast<float>(denom);
  return kMaxVisualDepthMeters - t * (kMaxVisualDepthMeters - kMinVisualDepthMeters);
}

float median_depth_in_roi_meters(const cv::Mat& depth_mm, const cv::Rect& roi) {
  if (depth_mm.empty() || depth_mm.type() != CV_16UC1) {
    return fallback_depth_for_y(roi.y + roi.height / 2, std::max(1, depth_mm.rows));
  }

  const cv::Rect image_bounds(0, 0, depth_mm.cols, depth_mm.rows);
  const cv::Rect clipped_roi = roi & image_bounds;
  std::vector<float> values;
  values.reserve(static_cast<size_t>(std::max(0, clipped_roi.area())));

  for (int y = clipped_roi.y; y < clipped_roi.y + clipped_roi.height; ++y) {
    const uint16_t* row = depth_mm.ptr<uint16_t>(y);
    for (int x = clipped_roi.x; x < clipped_roi.x + clipped_roi.width; ++x) {
      const uint16_t value = row[x];
      if (value > 0 && value < kInvalidDepthMillimeters) {
        values.push_back(static_cast<float>(value) / 1000.0F);
      }
    }
  }

  if (values.empty()) {
    return fallback_depth_for_y(roi.y + roi.height / 2, std::max(1, depth_mm.rows));
  }

  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

cv::Mat visualize_depth(const cv::Mat& depth_mm, const cv::Size& output_size) {
  cv::Mat resized_depth;
  if (depth_mm.empty() || depth_mm.type() != CV_16UC1 || output_size.empty()) {
    return cv::Mat(output_size, CV_8UC3, cv::Scalar(0, 0, 0));
  }
  if (depth_mm.size() == output_size) {
    resized_depth = depth_mm;
  } else {
    cv::resize(depth_mm, resized_depth, output_size, 0, 0, cv::INTER_NEAREST);
  }

  cv::Mat normalized(resized_depth.size(), CV_8UC1, cv::Scalar(0));
  cv::Mat invalid_mask(resized_depth.size(), CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < resized_depth.rows; ++y) {
    const uint16_t* depth_row = resized_depth.ptr<uint16_t>(y);
    uint8_t* normalized_row = normalized.ptr<uint8_t>(y);
    uint8_t* invalid_row = invalid_mask.ptr<uint8_t>(y);
    for (int x = 0; x < resized_depth.cols; ++x) {
      const uint16_t depth = depth_row[x];
      if (depth == 0 || depth >= kInvalidDepthMillimeters) {
        invalid_row[x] = 255;
        continue;
      }
      const float depth_meters = static_cast<float>(depth) / 1000.0F;
      const float clamped = std::clamp(depth_meters, kMinVisualDepthMeters, kMaxVisualDepthMeters);
      const float inverse = (kMaxVisualDepthMeters - clamped) /
                            (kMaxVisualDepthMeters - kMinVisualDepthMeters);
      normalized_row[x] = static_cast<uint8_t>(std::round(inverse * 255.0F));
    }
  }

  cv::Mat color;
  cv::applyColorMap(normalized, color, cv::COLORMAP_JET);
  color.setTo(cv::Scalar(0, 0, 0), invalid_mask);
  return color;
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
  const double font_scale = std::max(0.35, static_cast<double>(std::min(image.cols, image.rows)) / 420.0);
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
      const cv::Point origin(x0 + std::max(2, (x1 - x0) / 18),
                             y0 + std::max(12, (y1 - y0) / 2));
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

**Step 2: Run tests and verify GREEN**

Run:

```bash
cmake --build build --target reference_visualization_test
ctest --test-dir build -R reference_visualization_test --output-on-failure
```

Expected: `reference_visualization_test` passes.

---

## Task 3: Add `reference_visual_mode` parameter

**Files:**
- Modify: `hobot_stereonet/include/stereonet_component.h`
- Modify: `hobot_stereonet/src/stereonet_component.cpp`
- Modify: `hobot_stereonet/launch/stereonet_model.launch.py`

**Step 1: Add member variable**

In `hobot_stereonet/include/stereonet_component.h`, add near render settings:

```cpp
bool reference_visual_mode_ = false;
```

**Step 2: Declare/read parameter**

In `StereoNetNode::parameter_configuration()` near `render_type_` parameters:

```cpp
reference_visual_mode_ = this->declare_parameter("reference_visual_mode", reference_visual_mode_);
RCLCPP_INFO_STREAM(this->get_logger(), "reference_visual_mode: " << reference_visual_mode_);
```

**Step 3: Add launch argument**

In `hobot_stereonet/launch/stereonet_model.launch.py`, add to `node_params`:

```python
{'name':'reference_visual_mode', 'default_value':'False', 'description':'use offline reference-style depth visualization'},
```

**Step 4: Build check**

Run:

```bash
cmake --build build --target stereonet_model_node
```

Expected: target compiles, or build environment reports missing ROS2/Horizon dependencies.

---

## Task 4: Use reference helpers in visual publishing

**Files:**
- Modify: `hobot_stereonet/src/stereonet_component.cpp`
- Modify: `hobot_stereonet/CMakeLists.txt`

**Step 1: Include helper header**

Add near existing includes:

```cpp
#include "reference_visualization.h"
```

**Step 2: Add implementation file to targets**

In `CMakeLists.txt`, add `src/reference_visualization.cpp` to:
- `stereonet_model_node`
- `stereonet_model`

**Step 3: Add reference branch in `pub_visual_image()`**

After top image copy and before existing render-type logic, branch:

```cpp
if (reference_visual_mode_) {
  const cv::Mat reference_depth = depth_img.empty() ? pub_raw_data.depth_img : depth_img;
  cv::Mat depth_for_visual = reference_depth;
  if (!depth_for_visual.empty() && depth_for_visual.size() != bgr_image.size()) {
    cv::resize(depth_for_visual, depth_for_visual, bgr_image.size(), 0, 0, cv::INTER_NEAREST);
  }

  cv::Mat bottom = reference_visualization::visualize_depth(depth_for_visual, bgr_image.size());
  bottom.copyTo(visual_img(cv::Rect(0, bgr_image.rows, bgr_image.cols, bgr_image.rows)));

  cv::Mat top_panel = visual_img(cv::Rect(0, 0, bgr_image.cols, bgr_image.rows));
  cv::Mat bottom_panel = visual_img(cv::Rect(0, bgr_image.rows, bgr_image.cols, bgr_image.rows));
  reference_visualization::draw_depth_grid(top_panel, depth_for_visual);
  reference_visualization::draw_depth_grid(bottom_panel, depth_for_visual);
} else {
  // Existing render_type/filter/grid implementation remains here.
}
```

Move the existing render and current grid loop into the `else` block unchanged.

**Step 4: Run helper tests**

Run:

```bash
cmake --build build --target reference_visualization_test
ctest --test-dir build -R reference_visualization_test --output-on-failure
```

Expected: tests pass.

**Step 5: Run node build**

Run:

```bash
cmake --build build --target stereonet_model_node
```

Expected: target compiles, or exact missing dependency is reported.

---

## Task 5: Verify behavior and review

**Files:**
- No production changes expected unless review finds issues.

**Step 1: Static check for default behavior**

Inspect `pub_visual_image()` and verify:
- `reference_visual_mode_ == false` reaches the old `render_type_` path.
- `reference_visual_mode_ == true` reaches the new fixed depth visualization path.
- The published topic remains `~/stereonet_visual`.

**Step 2: Optional launch-level manual check**

If ROS2 environment is available, run with local images:

```bash
ros2 launch hobot_stereonet stereonet_offline_infer.launch.py reference_visual_mode:=True
```

Expected:
- `/StereoNetNode/stereonet_visual` still publishes.
- Web output uses black invalid areas and ROI-median labels closer to offline reference style.

**Step 3: Run C++ review**

Use the C++ review path after code changes:

```text
Use cpp-review / cpp-reviewer on changed files.
```

Address CRITICAL/HIGH issues before completion.

**Step 4: Final verification summary**

Report:
- commands run
- pass/fail status
- any environment blockers
- changed files
- whether production behavior is gated by `reference_visual_mode`

---

## Notes

- Do not change ROS topics or websocket/codec launch wiring.
- Do not change model inference, calibration, or `convert_depth()`.
- Keep helpers small and OpenCV-only to make them testable without ROS runtime.
- Use `CV_16UC1` millimeter depth as the source of truth in online reference mode.
