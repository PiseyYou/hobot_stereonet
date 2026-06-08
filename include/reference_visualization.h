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
