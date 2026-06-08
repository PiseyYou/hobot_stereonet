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
  const int safe_rows = std::max(1, rows);
  const int clamped_y = std::clamp(y, 0, safe_rows - 1);
  const float t = (static_cast<float>(clamped_y) + 0.5F) / static_cast<float>(safe_rows);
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
