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
