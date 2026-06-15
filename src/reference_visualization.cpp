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

cv::Mat ensure_bgr(const cv::Mat& image) {
  if (image.empty()) {
    return cv::Mat();
  }
  if (image.type() == CV_8UC3) {
    return image.clone();
  }
  cv::Mat bgr;
  if (image.channels() == 1) {
    cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
  } else if (image.channels() == 4) {
    cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
  }
  return bgr;
}

cv::Mat resize_to_cell(const cv::Mat& image, const cv::Size& cell_size,
                       int interpolation = cv::INTER_LINEAR) {
  if (image.empty() || cell_size.empty()) {
    return cv::Mat();
  }
  if (image.size() == cell_size) {
    return image.clone();
  }
  cv::Mat resized;
  cv::resize(image, resized, cell_size, 0, 0, interpolation);
  return resized;
}

struct ProjectedPoint {
  float forward = 0.0F;
  float lateral = 0.0F;
  float height = 0.0F;
  cv::Vec3b rgb = {0, 0, 0};
  cv::Vec3b depth_color = {0, 0, 0};
};

struct ProjectionRanges {
  float max_depth = kMaxVisualDepthMeters;
  float max_abs_lateral = 1.0F;
  float min_height = -0.2F;
  float max_height = 1.0F;
};

std::vector<ProjectedPoint> collect_projected_points(const cv::Mat& bgr_image,
                                                     const cv::Mat& depth_mm,
                                                     float camera_fx,
                                                     float camera_fy,
                                                     float camera_cx,
                                                     float camera_cy,
                                                     const ProjectionRanges& ranges) {
  std::vector<ProjectedPoint> points;
  if (bgr_image.empty() || depth_mm.empty() || depth_mm.type() != CV_16UC1 ||
      camera_fx == 0.0F || camera_fy == 0.0F) {
    return points;
  }

  cv::Mat color_at_depth = resize_to_cell(ensure_bgr(bgr_image), depth_mm.size());
  cv::Mat depth_color = visualize_depth(depth_mm, depth_mm.size());
  const int step = std::max(1, std::min(depth_mm.cols, depth_mm.rows) / 360);
  points.reserve(static_cast<size_t>((depth_mm.rows / step + 1) * (depth_mm.cols / step + 1)));

  for (int y = 0; y < depth_mm.rows; y += step) {
    const uint16_t* depth_row = depth_mm.ptr<uint16_t>(y);
    const cv::Vec3b* rgb_row = color_at_depth.ptr<cv::Vec3b>(y);
    const cv::Vec3b* depth_color_row = depth_color.ptr<cv::Vec3b>(y);
    for (int x = 0; x < depth_mm.cols; x += step) {
      const uint16_t raw_depth = depth_row[x];
      if (!is_valid_depth(raw_depth)) {
        continue;
      }

      const float forward = static_cast<float>(raw_depth) / 1000.0F;
      if (!std::isfinite(forward) || forward <= 0.0F || forward > ranges.max_depth) {
        continue;
      }

      const float lateral = (camera_cx - static_cast<float>(x)) / camera_fx * forward;
      const float height = (camera_cy - static_cast<float>(y)) / camera_fy * forward;
      if (height < ranges.min_height || height > ranges.max_height) {
        continue;
      }

      ProjectedPoint point;
      point.forward = forward;
      point.lateral = lateral;
      point.height = height;
      point.rgb = rgb_row[x];
      point.depth_color = depth_color_row[x];
      points.push_back(point);
    }
  }

  return points;
}

ProjectionRanges make_projection_ranges(const std::vector<ProjectedPoint>& points,
                                        float max_depth_meters,
                                        float height_min_meters,
                                        float height_max_meters) {
  ProjectionRanges ranges;
  ranges.max_depth = std::isfinite(max_depth_meters) && max_depth_meters > 0.1F
                         ? max_depth_meters
                         : kMaxVisualDepthMeters;
  ranges.min_height = std::isfinite(height_min_meters) ? height_min_meters : -0.2F;
  ranges.max_height = std::isfinite(height_max_meters) ? height_max_meters : 1.0F;
  if (ranges.max_height <= ranges.min_height) {
    ranges.min_height = -0.2F;
    ranges.max_height = 1.0F;
  }

  float max_abs_lateral = 1.0F;
  for (const ProjectedPoint& point : points) {
    max_abs_lateral = std::max(max_abs_lateral, std::abs(point.lateral));
  }
  ranges.max_abs_lateral = std::clamp(max_abs_lateral * 1.08F, 1.0F, 8.0F);
  return ranges;
}

enum class ProjectionView {
  kSide,
  kBird,
  kFront
};

cv::Point project_point(const ProjectedPoint& point,
                        ProjectionView view,
                        const ProjectionRanges& ranges,
                        const cv::Size& cell_size) {
  const int max_x = std::max(0, cell_size.width - 1);
  const int max_y = std::max(0, cell_size.height - 1);
  const float height_span = std::max(0.001F, ranges.max_height - ranges.min_height);

  float u = 0.0F;
  float v = 0.0F;
  switch (view) {
    case ProjectionView::kSide:
      u = point.forward / ranges.max_depth;
      v = (ranges.max_height - point.height) / height_span;
      break;
    case ProjectionView::kBird:
      u = (point.lateral + ranges.max_abs_lateral) / (2.0F * ranges.max_abs_lateral);
      v = 1.0F - point.forward / ranges.max_depth;
      break;
    case ProjectionView::kFront:
      u = (point.lateral + ranges.max_abs_lateral) / (2.0F * ranges.max_abs_lateral);
      v = (ranges.max_height - point.height) / height_span;
      break;
  }

  const int x = std::clamp(static_cast<int>(std::lround(u * max_x)), 0, max_x);
  const int y = std::clamp(static_cast<int>(std::lround(v * max_y)), 0, max_y);
  return cv::Point(x, y);
}

cv::Mat draw_projection(const std::vector<ProjectedPoint>& points,
                        ProjectionView view,
                        const ProjectionRanges& ranges,
                        const cv::Size& cell_size,
                        bool use_depth_color) {
  cv::Mat panel(cell_size, CV_8UC3, cv::Scalar(0, 0, 0));
  if (cell_size.empty()) {
    return panel;
  }

  const int radius = std::max(1, std::min(cell_size.width, cell_size.height) / 360);
  for (const ProjectedPoint& point : points) {
    const cv::Point image_point = project_point(point, view, ranges, cell_size);
    const cv::Vec3b color = use_depth_color ? point.depth_color : point.rgb;
    cv::circle(panel, image_point, radius, cv::Scalar(color[0], color[1], color[2]), -1, cv::LINE_AA);
  }
  return panel;
}

cv::Mat make_overlay(const cv::Mat& bgr_image, const cv::Mat& depth_mm, const cv::Size& cell_size) {
  cv::Mat base = resize_to_cell(ensure_bgr(bgr_image), cell_size);
  cv::Mat depth_color = visualize_depth(depth_mm, cell_size);
  if (base.empty()) {
    return depth_color;
  }
  if (depth_color.empty()) {
    return base;
  }

  cv::Mat overlay;
  cv::addWeighted(base, 0.58, depth_color, 0.42, 0.0, overlay);

  cv::Mat resized_depth;
  if (!depth_mm.empty() && depth_mm.type() == CV_16UC1) {
    cv::resize(depth_mm, resized_depth, cell_size, 0, 0, cv::INTER_NEAREST);
    cv::Mat invalid_mask(cell_size, CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < resized_depth.rows; ++y) {
      const uint16_t* depth_row = resized_depth.ptr<uint16_t>(y);
      uint8_t* mask_row = invalid_mask.ptr<uint8_t>(y);
      for (int x = 0; x < resized_depth.cols; ++x) {
        if (!is_valid_depth(depth_row[x])) {
          mask_row[x] = 255;
        }
      }
    }
    base.copyTo(overlay, invalid_mask);
  }

  return overlay;
}

cv::Mat hconcat_three(const cv::Mat& left, const cv::Mat& middle, const cv::Mat& right) {
  cv::Mat pair;
  cv::Mat row;
  cv::hconcat(left, middle, pair);
  cv::hconcat(pair, right, row);
  return row;
}

void draw_separators(cv::Mat& image, int cell_width, int cell_height) {
  if (image.empty() || cell_width <= 0 || cell_height <= 0) {
    return;
  }
  const cv::Scalar white(255, 255, 255);
  const int thickness = std::max(1, std::min(cell_width, cell_height) / 260);
  for (int col = 1; col < 3; ++col) {
    const int x = std::min(image.cols - 1, col * cell_width);
    cv::line(image, cv::Point(x, 0), cv::Point(x, image.rows - 1), white, thickness, cv::LINE_AA);
  }
  for (int row = 1; row < 3; ++row) {
    const int y = std::min(image.rows - 1, row * cell_height);
    cv::line(image, cv::Point(0, y), cv::Point(image.cols - 1, y), white, thickness, cv::LINE_AA);
  }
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

cv::Mat compose_reference_layout(const cv::Mat& bgr_image,
                                 const cv::Mat& depth_mm,
                                 float camera_fx,
                                 float camera_fy,
                                 float camera_cx,
                                 float camera_cy,
                                 float max_depth_meters,
                                 float height_min_meters,
                                 float height_max_meters) {
  const cv::Mat top_left = ensure_bgr(bgr_image);
  if (top_left.empty()) {
    return cv::Mat();
  }

  const cv::Size cell_size = top_left.size();
  cv::Mat top_middle = visualize_depth(depth_mm, cell_size);
  cv::Mat top_right = make_overlay(top_left, depth_mm, cell_size);
  if (top_middle.empty()) {
    top_middle = cv::Mat(cell_size, CV_8UC3, cv::Scalar(0, 0, 0));
  }
  if (top_right.empty()) {
    top_right = top_left.clone();
  }

  ProjectionRanges initial_ranges;
  initial_ranges.max_depth = std::isfinite(max_depth_meters) && max_depth_meters > 0.1F
                                 ? max_depth_meters
                                 : kMaxVisualDepthMeters;
  initial_ranges.min_height = std::isfinite(height_min_meters) ? height_min_meters : -0.2F;
  initial_ranges.max_height = std::isfinite(height_max_meters) ? height_max_meters : 1.0F;
  if (initial_ranges.max_height <= initial_ranges.min_height) {
    initial_ranges.min_height = -0.2F;
    initial_ranges.max_height = 1.0F;
  }

  const std::vector<ProjectedPoint> projected_points =
      collect_projected_points(top_left, depth_mm, camera_fx, camera_fy, camera_cx, camera_cy,
                               initial_ranges);
  const ProjectionRanges ranges = make_projection_ranges(projected_points,
                                                         initial_ranges.max_depth,
                                                         initial_ranges.min_height,
                                                         initial_ranges.max_height);

  const cv::Mat label_side = draw_projection(projected_points, ProjectionView::kSide,
                                             ranges, cell_size, true);
  const cv::Mat label_bird = draw_projection(projected_points, ProjectionView::kBird,
                                             ranges, cell_size, true);
  const cv::Mat label_front = draw_projection(projected_points, ProjectionView::kFront,
                                              ranges, cell_size, true);
  const cv::Mat rgb_side = draw_projection(projected_points, ProjectionView::kSide,
                                           ranges, cell_size, false);
  const cv::Mat rgb_bird = draw_projection(projected_points, ProjectionView::kBird,
                                           ranges, cell_size, false);
  const cv::Mat rgb_front = draw_projection(projected_points, ProjectionView::kFront,
                                            ranges, cell_size, false);

  const cv::Mat top_row = hconcat_three(top_left, top_middle, top_right);
  const cv::Mat middle_row = hconcat_three(label_side, label_bird, label_front);
  const cv::Mat bottom_row = hconcat_three(rgb_side, rgb_bird, rgb_front);

  cv::Mat first_two_rows;
  cv::Mat final_image;
  cv::vconcat(top_row, middle_row, first_two_rows);
  cv::vconcat(first_two_rows, bottom_row, final_image);
  draw_separators(final_image, cell_size.width, cell_size.height);
  return final_image;
}

}  // namespace reference_visualization
}  // namespace stereonet
