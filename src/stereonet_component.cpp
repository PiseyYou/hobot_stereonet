//
// Created by zhy on 7/1/24.
//
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <dirent.h>
#include <filesystem>
#include <limits>
#include <utility>
#include <rclcpp_components/register_node_macro.hpp>
#include "reference_visualization.h"
#include "stereonet_component.h"
#include "pcl_filter.h"


namespace stereonet {
namespace fs = std::filesystem;

namespace {

double stamp_to_seconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

}  // namespace

void StereoNetNode::save_mat_to_bin(const cv::Mat &mat, const std::string &filename)
{
  if (mat.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "=> The input matrix is empty!");
    return;
  }

  std::ofstream ofs(filename, std::ios::binary);
  if (!ofs.is_open())
  {
    RCLCPP_ERROR(this->get_logger(), "=> Failed to open file for writing!");
    return;
  }

  const uchar *dataPtr = mat.data;
  size_t dataSize = mat.total() * mat.elemSize();
  // RCLCPP_INFO(this->get_logger(), "=> dataSize: %ld, mat.total(): %ld, mat.elemSize(): %ld", dataSize, mat.total(), mat.elemSize());

  ofs.write(reinterpret_cast<const char *>(dataPtr), dataSize);

  ofs.close();
}

int StereoNetNode::inference(inference_data_t &inference_data,
                             std::vector<float> &points) {
  bool is_nv12;
  cv::Mat &left_img = inference_data.left_sub_img.image;
  cv::Mat &right_img = inference_data.right_sub_img.image;
  inference_data.left_sub_img.origin_height = left_img.rows;
  inference_data.left_sub_img.origin_width = left_img.cols;
  inference_data.right_sub_img.origin_height = right_img.rows;
  inference_data.right_sub_img.origin_width = right_img.cols;
  inference_data.left_sub_img.model_roi = cv::Rect(0, 0, left_img.cols, left_img.rows);
  inference_data.left_sub_img.model_roi_is_crop = false;
  inference_data.right_sub_img.model_roi = cv::Rect(0, 0, right_img.cols, right_img.rows);
  inference_data.right_sub_img.model_roi_is_crop = false;
  //std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  //std::cout << "width: " << left_img.cols << " height: " << left_img.rows << std::endl;
  is_nv12 = inference_data.left_sub_img.image_type == sub_image_type::NV12;
  cv::Mat model_left_img = left_img;
  cv::Mat model_right_img = right_img;
  if (is_nv12) {
    if (left_img.rows * 2 / 3 != model_input_h_ || left_img.cols != model_input_w_
        || right_img.rows * 2 / 3 != model_input_h_ || right_img.cols != model_input_w_) {
      RCLCPP_FATAL(this->get_logger(), "when encoding of image is nv12, "
                                       "the size(%d, %d) of image MUST equal to size(%d, %d) of model",
                   left_img.cols, left_img.rows,
                   model_input_w_, model_input_h_);
      return -1;
    }
  } else {
    if (left_img.rows != model_input_h_ || left_img.cols != model_input_w_ ||
        right_img.rows != model_input_h_ || right_img.cols != model_input_w_) {
      thread_local cv::Mat resized_left_img;
      thread_local cv::Mat resized_right_img;
      cv::resize(left_img, resized_left_img,
                 cv::Size(model_input_w_, model_input_h_));
      cv::resize(right_img, resized_right_img,
                 cv::Size(model_input_w_, model_input_h_));
      model_left_img = resized_left_img;
      model_right_img = resized_right_img;
    }
  }

  //std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  //std::cout << "width: " << left_img.cols << " height: " << left_img.rows << std::endl;
  return stereonet_process_->stereonet_inference(model_left_img, model_right_img,
                                                 is_nv12, points);
}

int StereoNetNode::pub_depth_image(const pub_data_t &pub_raw_data) {
  cv_bridge::CvImage img_bridge;
  sensor_msgs::msg::Image depth_img_msg;
  const cv::Mat &depth_img = pub_raw_data.depth_img;

  if (depth_image_pub_->get_subscription_count() < 1) return 0;

  img_bridge = cv_bridge::CvImage(pub_raw_data.left_sub_img.header,
                                  "mono16", depth_img);
  img_bridge.toImageMsg(depth_img_msg);
  depth_image_pub_->publish(depth_img_msg);
  return 0;
}

int StereoNetNode::pub_visual_image(pub_data_t &pub_raw_data) {
  cv_bridge::CvImage img_bridge;
  sensor_msgs::msg::Image visual_img_msg;
  const cv::Mat &image = pub_raw_data.left_sub_img.image;
  const std::vector<float> &points = pub_raw_data.points;
  cv::Mat &depth_img = pub_raw_data.model_depth_img;
  cv::Mat bgr_image;
  if (visual_image_pub_->get_subscription_count() < 1 && !save_image_all_) return 0;

  if (pub_raw_data.left_sub_img.image_type == sub_image_type::NV12) {
    cv::cvtColor(image, bgr_image, cv::COLOR_YUV2BGR_NV12);
  } else {
    bgr_image = image;
  }

  cv::Mat disp_mat;
  if (pub_raw_data.image_size_points.size() ==
      static_cast<size_t>(bgr_image.rows * bgr_image.cols)) {
    disp_mat = cv::Mat(bgr_image.rows, bgr_image.cols, CV_32FC1,
                       pub_raw_data.image_size_points.data());
  } else if (points.size() == static_cast<size_t>(depth_w_ * depth_h_)) {
    disp_mat = cv::Mat(depth_h_, depth_w_, CV_32FC1,
                       const_cast<float *>(points.data()));
  }

  cv::Mat depth_for_visual = pub_raw_data.depth_img.empty()
                                 ? depth_img
                                 : pub_raw_data.depth_img;
  cv::Mat visual_img(bgr_image.rows * 2, bgr_image.cols, CV_8UC3);
  bgr_image.copyTo(visual_img(cv::Rect(0, 0, bgr_image.cols, bgr_image.rows)));

  cv::Mat bottom_panel =
      reference_visualization::visualize_depth(depth_for_visual, bgr_image.size());
  if (bottom_panel.empty()) {
    bottom_panel = cv::Mat(bgr_image.size(), CV_8UC3, cv::Scalar(0, 0, 0));
  }
  bottom_panel.copyTo(visual_img(cv::Rect(0, bgr_image.rows,
                                          bgr_image.cols, bgr_image.rows)));

  cv::Mat top_roi = visual_img(cv::Rect(0, 0, bgr_image.cols, bgr_image.rows));
  cv::Mat bottom_roi = visual_img(cv::Rect(0, bgr_image.rows,
                                           bgr_image.cols, bgr_image.rows));
  reference_visualization::draw_depth_grid(top_roi, depth_for_visual);
  reference_visualization::draw_depth_grid(bottom_roi, depth_for_visual);

  if (depth_compare) {
    {
      std::lock_guard<std::mutex> lck(compare_visual_mtx_);

      cv::Mat compare_visual = compare_visual_;
      if (!compare_visual.empty() && compare_visual.rows != visual_img.rows) {
        const int compare_width = std::max(1, compare_visual.cols * visual_img.rows / compare_visual.rows);
        cv::resize(compare_visual, compare_visual, cv::Size(compare_width, visual_img.rows), 0, 0,
                   cv::INTER_NEAREST);
      }
      if (!compare_visual.empty()) {
        cv::hconcat(visual_img, compare_visual, visual_img);
      }
    }
  }

  img_bridge = cv_bridge::CvImage(pub_raw_data.left_sub_img.header,
                                  "bgr8", visual_img);
  img_bridge.toImageMsg(visual_img_msg);
  visual_image_pub_->publish(visual_img_msg);
//  static uint32_t i = 0;
//  std::ofstream result(std::to_string(i) + ".txt", std::ios::out);
//  cv::imwrite(std::to_string(i) + ".jpg", visual_img);
//  i++;
//  result << pub_raw_data.depth_img;
  
  if (save_image_all_)
  {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!directory_created_) {
      directory_created_ = true;
      fs::create_directories(save_image_dir_);
      RCLCPP_WARN_STREAM(this->get_logger(),
                         "=> save image dir: " << fs::absolute(save_image_dir_).string());
    }

    if (save_cnt_ == 0)
    {
      std::stringstream ss;
      ss << "[fx, fy, cx, cy, baseline] = [" << camera_fx << ", "<< camera_fy << ", "<< camera_cx << ", "<< camera_cy << ", " << base_line * 1000 << "]" << std::endl;
      std::string result = ss.str();
      const std::string calib_path = save_image_dir_ + "/calib_param.txt";
      std::ofstream outFile(calib_path);
      if (outFile.is_open()) {
        outFile << result;
        outFile.close();
        RCLCPP_WARN_STREAM(this->get_logger(), "=> calib param save to: " << calib_path);
      } else {
        RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to open calib path: " << calib_path);
      }
    }

    if (save_freq_ <= 1 || save_cnt_ % save_freq_ == 0)
    {
      const cv::Mat &left_image = pub_raw_data.left_sub_img.image;
      const cv::Mat &right_image = pub_raw_data.right_sub_img.image;
      cv::Mat left_img_bgr;
      cv::Mat right_img_bgr;
      if (pub_raw_data.left_sub_img.image_type == sub_image_type::NV12) {
        cv::cvtColor(left_image, left_img_bgr, cv::COLOR_YUV2BGR_NV12);
        cv::cvtColor(right_image, right_img_bgr, cv::COLOR_YUV2BGR_NV12);
      } else {
        left_img_bgr = left_image;
        right_img_bgr = right_image;
      }
      save_images_with_nv12(left_img_bgr, right_img_bgr, image_format_);

      // cv::Mat disp_img = cv::Mat(left_img_bgr.rows, left_img_bgr.cols, CV_32FC1);
      // std::memcpy(disp_img.data, points.data(), points.size() * sizeof(float));
      std::stringstream ss;
      ss << std::setw(6) << std::setfill('0') << save_cnt_;
      std::string disp_path = save_image_dir_ + "/disp" + ss.str() + ".pfm";
      std::string depth_path = save_image_dir_ + "/depth" + ss.str() + ".png";
      std::string visual_path = save_image_dir_ + "/visual" + ss.str() + ".png";
      if (!disp_mat.empty() && !cv::imwrite(disp_path, disp_mat)) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to save: " << disp_path);
      }
      if (!depth_img.empty() && !cv::imwrite(depth_path, depth_img)) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to save: " << depth_path);
      }
      if (!cv::imwrite(visual_path, visual_img)) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to save: " << visual_path);
      } else {
        RCLCPP_WARN_STREAM(this->get_logger(), "=> visual save to: " << visual_path);
      }
    }

    save_cnt_++;
  }
  
  return 0;
}

int StereoNetNode::pub_rectified_image(const pub_data_t &pub_raw_data) {
  if (rectified_image_pub_->get_subscription_count() > 0) {
    sensor_msgs::msg::Image pub_img_msg;
    const cv::Mat &image = pub_raw_data.left_sub_img.image;
    int height = image.rows;
    int width = image.cols;
    const uint8_t* nv12_data_ptr = nullptr;
    cv::Mat nv12_image;

    pub_img_msg.header = pub_raw_data.left_sub_img.header;
    pub_img_msg.height = height;
    pub_img_msg.width = width;

    if (pub_rectified_bgr_) {
      pub_img_msg.encoding = "bgr8";



      
      pub_img_msg.step = width * 3;
      size_t data_len = pub_img_msg.width * pub_img_msg.height * 3;
      pub_img_msg.data.resize(data_len);
      memcpy(pub_img_msg.data.data(), image.data, data_len);
    } else {
      pub_img_msg.encoding = "nv12";
      pub_img_msg.step = width;
      if (pub_raw_data.left_sub_img.image_type == sub_image_type::NV12) {
        nv12_data_ptr = image.ptr<uint8_t>();
      } else {
        nv12_image = cv::Mat(height * 3 / 2, width, CV_8UC1);
        image_conversion::bgr24_to_nv12_neon(image.data, nv12_image.data, width, height);
        nv12_data_ptr = nv12_image.ptr<uint8_t>();
      }
      size_t data_len = pub_img_msg.width * pub_img_msg.height * 3 / 2;
      pub_img_msg.data.resize(data_len);
      memcpy(pub_img_msg.data.data(), nv12_data_ptr, data_len);
    }
    rectified_image_pub_->publish(pub_img_msg);
  }

  if (rectified_right_image_pub_->get_subscription_count() > 0) {
    sensor_msgs::msg::Image pub_img_msg;
    const cv::Mat &image = pub_raw_data.right_sub_img.image;
    int height = image.rows;
    int width = image.cols;
    const uint8_t* nv12_data_ptr = nullptr;
    cv::Mat nv12_image;

    pub_img_msg.header = pub_raw_data.right_sub_img.header;
    pub_img_msg.height = height;
    pub_img_msg.width = width;

    if (pub_rectified_bgr_) {
      pub_img_msg.encoding = "bgr8";
      pub_img_msg.step = width * 3;
      size_t data_len = pub_img_msg.width * pub_img_msg.height * 3;
      pub_img_msg.data.resize(data_len);
      memcpy(pub_img_msg.data.data(), image.data, data_len);
    } else {
      pub_img_msg.encoding = "nv12";
      pub_img_msg.step = width;
      if (pub_raw_data.right_sub_img.image_type == sub_image_type::NV12) {
        nv12_data_ptr = image.ptr<uint8_t>();
      } else {
        nv12_image = cv::Mat(height * 3 / 2, width, CV_8UC1);
        image_conversion::bgr24_to_nv12_neon(image.data, nv12_image.data, width, height);
        nv12_data_ptr = nv12_image.ptr<uint8_t>();
      }
      size_t data_len = pub_img_msg.width * pub_img_msg.height * 3 / 2;
      pub_img_msg.data.resize(data_len);
      memcpy(pub_img_msg.data.data(), nv12_data_ptr, data_len);
    }
    rectified_right_image_pub_->publish(pub_img_msg);
  }
  RCLCPP_WARN_ONCE(this->get_logger(),
                   "pub rectified image with topic name [%s]",
                   rectified_image_topic_.data());
  return 0;
}

int StereoNetNode::pub_pointcloud2(const pub_data_t &pub_raw_data) {
  uint32_t point_size = 0;
  const cv::Mat &image = pub_raw_data.left_sub_img.image;
  const cv::Mat &depth_img = pub_raw_data.model_depth_img;
  uint16_t *depth_ptr = reinterpret_cast<uint16_t *>(depth_img.data);

  if (pointcloud2_pub_->get_subscription_count() < 1) return 0;

  sensor_msgs::msg::PointCloud2 point_cloud_msg;
  sensor_msgs::PointCloud2Modifier modifier(point_cloud_msg);

  point_cloud_msg.header = pub_raw_data.left_sub_img.header;
  point_cloud_msg.is_dense = false;
  point_cloud_msg.fields.resize(4);
  point_cloud_msg.fields[0].name = "x";
  point_cloud_msg.fields[0].offset = 0;
  point_cloud_msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  point_cloud_msg.fields[0].count = 1;

  point_cloud_msg.fields[1].name = "y";
  point_cloud_msg.fields[1].offset = 4;
  point_cloud_msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  point_cloud_msg.fields[1].count = 1;

  point_cloud_msg.fields[2].name = "z";
  point_cloud_msg.fields[2].offset = 8;
  point_cloud_msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  point_cloud_msg.fields[2].count = 1;

  point_cloud_msg.fields[3].name = "rgb";
  point_cloud_msg.fields[3].offset = 12;
  point_cloud_msg.fields[3].datatype = sensor_msgs::msg::PointField::UINT32;
  point_cloud_msg.fields[3].count = 1;

  point_cloud_msg.height = 1;
  point_cloud_msg.point_step = 16;

  //  point_cloud_msg.width = (img_origin_width / 2) * (img_origin_height / 2);
  //  point_cloud_msg.row_step = point_cloud_msg.point_step * point_cloud_msg.width;
  point_cloud_msg.data.resize(
      (depth_w_ / 2) * (depth_h_ / 2) * point_cloud_msg.point_step *
          point_cloud_msg.height);

  float *pcd_data_ptr = reinterpret_cast<float *>(point_cloud_msg.data.data());
  cv::Mat pointcloud_bgr_image;
  if (pub_raw_data.left_sub_img.image_type == sub_image_type::NV12) {
    cv::cvtColor(image, pointcloud_bgr_image, cv::COLOR_YUV2BGR_NV12);
  } else {
    pointcloud_bgr_image = image;
  }
  if (!pointcloud_bgr_image.empty() &&
      (pointcloud_bgr_image.cols != depth_w_ || pointcloud_bgr_image.rows != depth_h_)) {
    if (pub_raw_data.left_sub_img.model_roi_is_crop) {
      const cv::Rect roi = pub_raw_data.left_sub_img.model_roi &
                           cv::Rect(0, 0, pointcloud_bgr_image.cols,
                                    pointcloud_bgr_image.rows);
      if (roi.size() == cv::Size(depth_w_, depth_h_)) {
        pointcloud_bgr_image = pointcloud_bgr_image(roi).clone();
      }
    } else {
      cv::resize(pointcloud_bgr_image, pointcloud_bgr_image,
                 cv::Size(depth_w_, depth_h_), 0, 0, cv::INTER_LINEAR);
    }
  }

  float model_cx = camera_cx;
  float model_cy = camera_cy;
  float model_fx = camera_fx;
  float model_fy = camera_fy;
  get_scaled_intrinsics(pub_raw_data.left_sub_img.origin_width,
                        pub_raw_data.left_sub_img.origin_height,
                        pub_raw_data.left_sub_img.model_roi,
                        pub_raw_data.left_sub_img.model_roi_is_crop,
                        depth_w_, depth_h_,
                        model_cx, model_cy, model_fx, model_fy);

  float fy;
  for (int y = 0; y < depth_h_; y += 2) {
    fy = (model_cy  - y) / model_fy;
    for (int x = 0; x < depth_w_; x += 2) {
      float depth = depth_ptr[y * depth_w_ + x] / 1000.0f;
      if (depth <= 0.0F || depth > pc_max_depth_) continue;
      //if (depth < height_min_ || depth > height_max_) continue;
      float X = (model_cx - x) / model_fx * depth;
      float Y = fy * depth;
      if (Y < height_min_ || Y > height_max_) {
        continue;
      }
      *pcd_data_ptr++ = depth;
      *pcd_data_ptr++ = X;
      *pcd_data_ptr++ = Y;
      cv::Vec3b pixel = pointcloud_bgr_image.empty()
                            ? cv::Vec3b(0, 0, 0)
                            : pointcloud_bgr_image.at<cv::Vec3b>(y, x);
      *(uint32_t *)pcd_data_ptr++ = (pixel[2] << 16) | (pixel[1] << 8) | (pixel[0] << 0);
      point_size++;
    }
  }
  point_cloud_msg.width = point_size;
  point_cloud_msg.row_step = point_cloud_msg.point_step * point_cloud_msg.width;
  point_cloud_msg.data.resize(point_size * point_cloud_msg.point_step *
      point_cloud_msg.height);

  if (need_pcl_filter_) {
    ScopeProcessTime t("pcl_filter");
    pcl_filter::applyfilter(point_cloud_msg,
                            leaf_size_, KMean_, stdv_);
  }

//  float32x4_t fx_vec = vdupq_n_f32(1 / camera_fx);
//  float32x4_t fy_vec = vdupq_n_f32(1 / camera_fy);
//  float32x4_t cx_vec = vdupq_n_f32(camera_cx);
//  float32x4_t cy_vec = vdupq_n_f32(camera_cy);
//  float32x4_t v1000 = vdupq_n_f32(0.001);
//  for (uint32_t y = 0; y < img_origin_height; y += 2) {
//    float32x4_t y_f32 = vdupq_n_f32(static_cast<float>(y));
//    for (uint32_t x = 0; x < img_origin_width; x += 8) {
//      uint32_t idx = y * img_origin_width + x;
//      uint32_t xx[4] = {x, x + 2, x + 4, x + 6};
//      uint16x4x2_t d = vld2_u16(&depth_ptr[idx]);
//      float32x4_t depth_f32 = vmulq_f32(vcvtq_f32_u32(vmovl_u16(d.val[0])), v1000);
//      float32x4_t x_f32 = vcvtq_f32_u32(vld1q_u32(xx));
//      x_f32 = vmulq_f32(vsubq_f32(x_f32, cx_vec), fx_vec);
//      y_f32 = vmulq_f32(vsubq_f32(y_f32, cy_vec), fy_vec);
//      float32x4x3_t pts = {vmulq_f32(x_f32, depth_f32),
//                           vmulq_f32(y_f32, depth_f32),
//                           depth_f32};
//      vst3q_f32(pcd_data_ptr, pts);
//      pcd_data_ptr += 12;
//    }
//  }
  {
    ScopeProcessTime t("pcd publisher");
    pointcloud2_pub_->publish(point_cloud_msg);
  }
  return 0;
}
//
//int StereoNetNode::pub_pointcloud2(const pub_data_t &pub_raw_data) {
//  const cv::Mat &image = pub_raw_data.left_sub_img.image;
//  const std::vector<float> &points = pub_raw_data.points;
//  std::vector<float> points_xyz;
//  int img_origin_width = image.cols;
//  int img_origin_height = image.rows;
//  sensor_msgs::msg::PointCloud2 point_cloud_msg;
//
//  point_cloud_msg.fields.resize(3);
//
//  point_cloud_msg.fields[0].name = "x";
//  point_cloud_msg.fields[0].offset = 0;
//  point_cloud_msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
//  point_cloud_msg.fields[0].count = 1;
//
//  point_cloud_msg.fields[1].name = "y";
//  point_cloud_msg.fields[1].offset = 4;
//  point_cloud_msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
//  point_cloud_msg.fields[1].count = 1;
//
//  point_cloud_msg.fields[2].name = "z";
//  point_cloud_msg.fields[2].offset = 8;
//  point_cloud_msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
//  point_cloud_msg.fields[2].count = 1;
//
//  points_xyz.reserve(points.size());
//
//  for (int y = 0; y < img_origin_height; ++y) {
//    for (int x = 0; x < img_origin_width; ++x) {
//      float depth = (camera_cx * base_line) / points[y * img_origin_width + x];
//      if (depth < height_min_ || depth > height_max_) continue;
//      float X = (x - camera_cx) / camera_fx * depth;
//      float Y = (y - camera_cy) / camera_fy * depth;
//      points_xyz.emplace_back(X);
//      points_xyz.emplace_back(Y);
//      points_xyz.emplace_back(depth);
//    }
//  }
//
//  point_cloud_msg.height = 1;
//  point_cloud_msg.is_bigendian = false;
//  point_cloud_msg.point_step = 12;
//  point_cloud_msg.is_dense = false;
//  point_cloud_msg.width = points_xyz.size() / 3;
//  point_cloud_msg.row_step = point_cloud_msg.point_step * point_cloud_msg.width;
//  point_cloud_msg.data.resize(point_cloud_msg.row_step * point_cloud_msg.height);
//
//
//  std::memcpy(point_cloud_msg.data.data(), points_xyz.data(), points_xyz.size() * 4);
//
//  pointcloud2_pub_->publish(point_cloud_msg);
//  return 0;
//}

void dump_rectified_image(cv::Mat &left_img, cv::Mat &right_img,
                          cv::Mat &rectified_left_img, cv::Mat &rectified_right_img) {
  std::stringstream iss;
  static std::atomic_int iii {0};
  cv::Mat img_src, img_rtf;
  cv::hconcat(left_img, right_img, img_src);
  cv::hconcat(rectified_left_img, rectified_right_img, img_rtf);
  for (int i = 0; i < 10; ++i) {
    cv::Point a, b;
    a.x = 0;
    a.y = img_rtf.rows / 10 * i;
    b.x = img_rtf.cols;
    b.y = img_rtf.rows / 10 * i;
    cv::line(img_rtf, a, b, cv::Scalar(0, 255, 0), 2);
  }
  iss << std::setw(6) << std::setfill('0') << iii++;
  auto image_seq = iss.str();
  cv::imwrite("./230ai_data/left" + image_seq + "_rectify.png", rectified_left_img);
  cv::imwrite("./230ai_data/right" + image_seq + "_rectify.png", rectified_right_img);
  cv::imwrite("./before.jpg", img_src);
  cv::imwrite("./after.jpg", img_rtf);
}

void StereoNetNode::save_images_with_nv12(cv::Mat &left_img, cv::Mat &right_img, const std::string &image_format) {
  std::stringstream iss;
  iss << std::setw(6) << std::setfill('0') << save_cnt_;
  auto image_seq = iss.str();
  const std::string left_path = save_image_dir_ + "/left" + image_seq + "." + image_format;
  const std::string right_path = save_image_dir_ + "/right" + image_seq + "." + image_format;
  if (!cv::imwrite(left_path, left_img)) {
    RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to save: " << left_path);
  }
  if (!cv::imwrite(right_path, right_img)) {
    RCLCPP_ERROR_STREAM(this->get_logger(), "=> failed to save: " << right_path);
  }

  if (save_image_to_nv12_)
  {
    cv::Mat left_img_nv12, right_img_nv12;
    image_conversion::bgr_to_nv12(left_img, left_img_nv12);
    image_conversion::bgr_to_nv12(right_img, right_img_nv12);
    save_mat_to_bin(left_img_nv12, save_image_dir_ + "/left" + image_seq + ".nv12");
    save_mat_to_bin(right_img_nv12, save_image_dir_ + "/right" + image_seq + ".nv12");
  }
}

void save_images(cv::Mat &left_img, cv::Mat &right_img, uint64_t ts,
    const std::string &image_format) {
  static std::atomic_bool directory_created{false};
  static std::atomic_int i {0};
  std::stringstream iss;
  cv::Mat image_combine;
  if (!directory_created) {
    directory_created = true;
    system("mkdir -p"
           " ./images/cam0/data/"
           " ./images/cam1/data/"
           " ./images/cam_combine/data/");
  }
  iss << std::setw(3) << std::setfill('0') << i++;
  auto image_seq = iss.str();
  cv::imwrite("./images/cam0/data/" + std::to_string(ts) + "." + image_format, left_img);
  cv::imwrite("./images/cam1/data/" + std::to_string(ts) + "." + image_format, right_img);
  //cv::vconcat(left_img, right_img, image_combine);
  //cv::imwrite("./images/cam_combine/data/combine_" + image_seq + "." + image_format, image_combine);
}

void StereoNetNode::stereo_image_cb(const sensor_msgs::msg::Image::SharedPtr img) {
  cv::Mat stereo_img, left_img, right_img;
  sub_image left_sub_img, right_sub_img;
  const std::string &encoding = img->encoding;
  int stereo_img_width, stereo_img_height;
  builtin_interfaces::msg::Time now = this->get_clock()->now();
  RCLCPP_DEBUG(this->get_logger(),
               "we have received stereo msg at: %ld.%09ld,\n"
               "timestamp of stereo is: %ld.%ld, latency is %f sec,\n"
               "encoding: %s, width: %d, height: %d",
               now.sec, now.nanosec,
               img->header.stamp.sec, img->header.stamp.nanosec,
               (rclcpp::Time(now) - rclcpp::Time(img->header.stamp)).seconds(),
               encoding.c_str(), img->width, img->height);
  if (stereo_combine_mode_ == 0) {
    stereo_img_width = img->width / 2;
    stereo_img_height = img->height;
  } else if (stereo_combine_mode_ == 1) {
    stereo_img_width = img->width;
    stereo_img_height = img->height / 2;
  }

  if (encoding == "nv12" || encoding == "NV12") {
    ScopeProcessTime t("nv12->bgr");
    stereo_img = cv::Mat(img->height, img->width, CV_8UC3);
    image_conversion::nv12_to_bgr24_neon(img->data.data(), stereo_img.data, img->width, img->height);
  } else if (encoding == "bgr8" || encoding == "BGR8") {
    ScopeProcessTime t("cv_bridge::toCvShare");
    stereo_img = cv_bridge::toCvShare(img)->image;
  }

  if (stereo_combine_mode_ == 0) {
    left_img = stereo_img(
        cv::Rect(0, 0, stereo_img_width, stereo_img_height));
    right_img = stereo_img(
        cv::Rect(stereo_img_width, 0, stereo_img_width, stereo_img_height));
  } else if (stereo_combine_mode_ == 1) {
    left_img = stereo_img(
        cv::Rect(0, 0, stereo_img_width, stereo_img_height));
    right_img = stereo_img(
        cv::Rect(0, stereo_img_height, stereo_img_width, stereo_img_height));
  }

  left_sub_img.image_type = sub_image_type::BGR;
  right_sub_img.image_type = sub_image_type::BGR;

  left_sub_img.image = left_img.clone();
  right_sub_img.image = right_img.clone();

  left_sub_img.header = img->header;
  right_sub_img.header = img->header;

  left_sub_img.origin_height = left_sub_img.image.rows;
  left_sub_img.origin_width = left_sub_img.image.cols;
  right_sub_img.origin_height = right_sub_img.image.rows;
  right_sub_img.origin_width = right_sub_img.image.cols;

  inference_data_t inference_data {left_sub_img, right_sub_img};
  if (inference_que_.size() > 5) {
    RCLCPP_WARN_THROTTLE(this->get_logger(),
                         *this->get_clock(), 5000, "inference que is full!");
    return;
  }
  inference_que_.put(inference_data);
}

bool StereoNetNode::decode_image_msg(const sensor_msgs::msg::Image &msg,
                                     cv::Mat &bgr_image) const {
  const std::string &encoding = msg.encoding;
  if (encoding == "nv12" || encoding == "NV12") {
    if (msg.data.size() < static_cast<size_t>(msg.width * msg.height * 3 / 2)) {
      RCLCPP_ERROR(this->get_logger(),
                   "invalid NV12 image data size: %zu, width: %u, height: %u",
                   msg.data.size(), msg.width, msg.height);
      return false;
    }
    bgr_image = cv::Mat(msg.height, msg.width, CV_8UC3);
    image_conversion::nv12_to_bgr24_neon(
        const_cast<uint8_t *>(msg.data.data()), bgr_image.data,
        msg.width, msg.height);
    return true;
  }

  if (encoding == "bgr8" || encoding == "BGR8") {
    bgr_image = cv::Mat(msg.height, msg.width, CV_8UC3,
                        const_cast<uint8_t *>(msg.data.data()), msg.step).clone();
    return !bgr_image.empty();
  }

  if (encoding == "rgb8" || encoding == "RGB8") {
    cv::Mat rgb_image(msg.height, msg.width, CV_8UC3,
                      const_cast<uint8_t *>(msg.data.data()), msg.step);
    cv::cvtColor(rgb_image, bgr_image, cv::COLOR_RGB2BGR);
    return !bgr_image.empty();
  }

  if (encoding == "mono8" || encoding == "MONO8") {
    cv::Mat mono_image(msg.height, msg.width, CV_8UC1,
                       const_cast<uint8_t *>(msg.data.data()), msg.step);
    cv::cvtColor(mono_image, bgr_image, cv::COLOR_GRAY2BGR);
    return !bgr_image.empty();
  }

  try {
    bgr_image = cv_bridge::toCvCopy(
        std::make_shared<sensor_msgs::msg::Image>(msg), "bgr8")->image;
    return !bgr_image.empty();
  } catch (const cv_bridge::Exception &e) {
    RCLCPP_ERROR(this->get_logger(), "failed to decode image encoding [%s]: %s",
                 encoding.c_str(), e.what());
    return false;
  }
}

bool StereoNetNode::decode_compressed_image_msg(
    const sensor_msgs::msg::CompressedImage &msg, cv::Mat &bgr_image) const {
  if (msg.data.empty()) {
    RCLCPP_WARN(this->get_logger(), "skip compressed image: data is empty");
    return false;
  }

  cv::Mat compressed_data(
      1, static_cast<int>(msg.data.size()), CV_8UC1,
      const_cast<uint8_t *>(msg.data.data()));
  bgr_image = cv::imdecode(compressed_data, cv::IMREAD_COLOR);
  if (bgr_image.empty()) {
    RCLCPP_ERROR(this->get_logger(),
                 "failed to decode compressed image, format: %s, size: %zu",
                 msg.format.c_str(), msg.data.size());
    return false;
  }

  return true;
}

bool StereoNetNode::enqueue_stereo_pair(const sensor_msgs::msg::Image &left_msg,
                                        const sensor_msgs::msg::Image &right_msg) {
  if (wait_for_camera_info_ && !camera_info_received_ &&
      !(left_camera_info_received_ && right_camera_info_received_)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "waiting for CameraInfo before stereo inference");
    return false;
  }

  cv::Mat left_img, right_img;
  if (!decode_image_msg(left_msg, left_img) || !decode_image_msg(right_msg, right_img)) {
    return false;
  }
  if (left_img.empty() || right_img.empty()) {
    RCLCPP_WARN(this->get_logger(), "skip stereo pair: decoded image is empty");
    return false;
  }
  if (left_img.size() != right_img.size()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "left/right image size mismatch, resize right from [%d, %d] to [%d, %d]",
                         right_img.cols, right_img.rows, left_img.cols, left_img.rows);
    cv::resize(right_img, right_img, left_img.size(), 0, 0, cv::INTER_LINEAR);
  }

  sub_image left_sub_img, right_sub_img;
  left_sub_img.image_type = sub_image_type::BGR;
  right_sub_img.image_type = sub_image_type::BGR;
  left_sub_img.image = left_img;
  right_sub_img.image = right_img;
  left_sub_img.header = left_msg.header;
  right_sub_img.header = right_msg.header;
  left_sub_img.origin_height = left_sub_img.image.rows;
  left_sub_img.origin_width = left_sub_img.image.cols;
  right_sub_img.origin_height = right_sub_img.image.rows;
  right_sub_img.origin_width = right_sub_img.image.cols;

  if (inference_que_.size() > 5) {
    RCLCPP_WARN_THROTTLE(this->get_logger(),
                         *this->get_clock(), 5000, "inference que is full!");
    return false;
  }
  inference_que_.put({left_sub_img, right_sub_img});
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                       "enqueue raw stereo pair: left stamp %.6f, right stamp %.6f, size [%d, %d]",
                       stamp_to_seconds(left_msg.header.stamp),
                       stamp_to_seconds(right_msg.header.stamp),
                       left_sub_img.image.cols, left_sub_img.image.rows);
  return true;
}

bool StereoNetNode::enqueue_stereo_pair(
    const sensor_msgs::msg::CompressedImage &left_msg,
    const sensor_msgs::msg::CompressedImage &right_msg) {
  if (wait_for_camera_info_ && !camera_info_received_ &&
      !(left_camera_info_received_ && right_camera_info_received_)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "waiting for CameraInfo before stereo inference");
    return false;
  }

  cv::Mat left_img, right_img;
  if (!decode_compressed_image_msg(left_msg, left_img) ||
      !decode_compressed_image_msg(right_msg, right_img)) {
    return false;
  }
  if (left_img.size() != right_img.size()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "left/right image size mismatch, resize right from [%d, %d] to [%d, %d]",
                         right_img.cols, right_img.rows, left_img.cols, left_img.rows);
    cv::resize(right_img, right_img, left_img.size(), 0, 0, cv::INTER_LINEAR);
  }

  sub_image left_sub_img, right_sub_img;
  left_sub_img.image_type = sub_image_type::BGR;
  right_sub_img.image_type = sub_image_type::BGR;
  left_sub_img.image = left_img;
  right_sub_img.image = right_img;
  left_sub_img.header = left_msg.header;
  right_sub_img.header = right_msg.header;
  left_sub_img.origin_height = left_sub_img.image.rows;
  left_sub_img.origin_width = left_sub_img.image.cols;
  right_sub_img.origin_height = right_sub_img.image.rows;
  right_sub_img.origin_width = right_sub_img.image.cols;

  if (inference_que_.size() > 5) {
    RCLCPP_WARN_THROTTLE(this->get_logger(),
                         *this->get_clock(), 5000, "inference que is full!");
    return false;
  }
  inference_que_.put({left_sub_img, right_sub_img});
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                       "enqueue compressed stereo pair: left stamp %.6f, right stamp %.6f, size [%d, %d]",
                       stamp_to_seconds(left_msg.header.stamp),
                       stamp_to_seconds(right_msg.header.stamp),
                       left_sub_img.image.cols, left_sub_img.image.rows);
  return true;
}

void StereoNetNode::try_enqueue_separate_stereo_pair() {
  sensor_msgs::msg::Image::ConstSharedPtr left_msg;
  sensor_msgs::msg::Image::ConstSharedPtr right_msg;
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    if (!new_left_image_ || !new_right_image_ ||
        !last_left_image_ || !last_right_image_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "waiting for raw stereo pair: left=%d right=%d",
                           new_left_image_, new_right_image_);
      return;
    }

    const double left_stamp = stamp_to_seconds(last_left_image_->header.stamp);
    const double right_stamp = stamp_to_seconds(last_right_image_->header.stamp);
    const double delay = left_stamp - right_stamp;
    if (std::abs(delay) > stereo_pair_time_tolerance_sec_) {
      if (delay > 0.0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "right image delay too large: %.6f s, waiting for newer right frame",
                             delay);
        new_right_image_ = false;
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "left image delay too large: %.6f s, waiting for newer left frame",
                             delay);
        new_left_image_ = false;
      }
      return;
    }

    left_msg = last_left_image_;
    right_msg = last_right_image_;
    new_left_image_ = false;
    new_right_image_ = false;
  }

  enqueue_stereo_pair(*left_msg, *right_msg);
}

void StereoNetNode::try_enqueue_compressed_stereo_pair() {
  sensor_msgs::msg::CompressedImage::ConstSharedPtr left_msg;
  sensor_msgs::msg::CompressedImage::ConstSharedPtr right_msg;
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    if (!new_left_compressed_image_ || !new_right_compressed_image_ ||
        !last_left_compressed_image_ || !last_right_compressed_image_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "waiting for compressed stereo pair: left=%d right=%d",
                           new_left_compressed_image_, new_right_compressed_image_);
      return;
    }

    const double left_stamp =
        stamp_to_seconds(last_left_compressed_image_->header.stamp);
    const double right_stamp =
        stamp_to_seconds(last_right_compressed_image_->header.stamp);
    const double delay = left_stamp - right_stamp;
    if (std::abs(delay) > stereo_pair_time_tolerance_sec_) {
      if (delay > 0.0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "right compressed image delay too large: %.6f s, waiting for newer right frame",
                             delay);
        new_right_compressed_image_ = false;
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "left compressed image delay too large: %.6f s, waiting for newer left frame",
                             delay);
        new_left_compressed_image_ = false;
      }
      return;
    }

    left_msg = last_left_compressed_image_;
    right_msg = last_right_compressed_image_;
    new_left_compressed_image_ = false;
    new_right_compressed_image_ = false;
  }

  enqueue_stereo_pair(*left_msg, *right_msg);
}

void StereoNetNode::left_image_cb(const sensor_msgs::msg::Image::ConstSharedPtr &img) {
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    last_left_image_ = img;
    new_left_image_ = true;
  }
  try_enqueue_separate_stereo_pair();
}

void StereoNetNode::right_image_cb(const sensor_msgs::msg::Image::ConstSharedPtr &img) {
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    last_right_image_ = img;
    new_right_image_ = true;
  }
  try_enqueue_separate_stereo_pair();
}

void StereoNetNode::left_compressed_image_cb(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr &img) {
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    last_left_compressed_image_ = img;
    new_left_compressed_image_ = true;
  }
  try_enqueue_compressed_stereo_pair();
}

void StereoNetNode::right_compressed_image_cb(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr &img) {
  {
    std::lock_guard<std::mutex> lock(stereo_pair_mtx_);
    last_right_compressed_image_ = img;
    new_right_compressed_image_ = true;
  }
  try_enqueue_compressed_stereo_pair();
}

void StereoNetNode::inference_func() {
  // std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  int ret = 0;
  cv::Mat rectified_left_image, rectified_right_image;
  std::vector<float> points;
  std::vector<float> image_size_points;
  cv::Mat depth;
  cv::Mat model_depth;
  while (is_running_ && rclcpp::ok()) {
    inference_data_t inference_data;
    if (inference_que_.get(inference_data)) {
      cv::Mat &left_image = inference_data.left_sub_img.image;
      cv::Mat &right_image = inference_data.right_sub_img.image;
      if (need_rectify_) {
        ScopeProcessTime t("stereo_rectify");
        for (auto & s : stereo_rectify_list_) {
          s->Rectify(left_image, right_image, rectified_left_image, rectified_right_image);
          left_image = rectified_left_image;
          right_image = rectified_right_image;
        }
      }

      if (save_image_) {
        save_images(inference_data.left_sub_img.image,
                    inference_data.right_sub_img.image,
                    inference_data.left_sub_img.header.stamp.sec * 1e9
                     + inference_data.left_sub_img.header.stamp.nanosec,
                     image_format_);
      }

      ret = inference(inference_data, points);
      if (ret != 0) {
        RCLCPP_ERROR(this->get_logger(), "inference failed.");
      } else {
        const sub_image &left_sub_img = inference_data.left_sub_img;
        const sub_image &right_sub_img = inference_data.right_sub_img;
        image_size_points.clear();
        pub_data_t pub_data{left_sub_img, right_sub_img,
                            std::move(points), std::move(image_size_points),
                            std::move(depth), std::move(model_depth)};
        pub_func(pub_data);
        points = std::move(pub_data.points);
        points.clear();
        image_size_points = std::move(pub_data.image_size_points);
        image_size_points.clear();
        depth = std::move(pub_data.depth_img);
        model_depth = std::move(pub_data.model_depth_img);
//        dump_one_point_disparity(pub_data,
//            inference_data.right_sub_img.image, 659, 301);
      }
    }
  }
  inference_que_.clear();
}

void StereoNetNode::dump_one_point_disparity(
    pub_data_t &pub_raw_data, const cv::Mat &right_image,
    int x, int y) {
  cv::Mat left_image = pub_raw_data.left_sub_img.image.clone();
  cv::Mat right_image2 = right_image.clone();
  std::vector<float> &points = pub_raw_data.points;
  auto disparity = points[y * left_image.cols + x];
  cv::circle(left_image, cv::Point(x, y), 10,
             cv::Scalar(255, 0, 0), 3);
  cv::circle(right_image2, cv::Point(x - disparity, y), 10,
             cv::Scalar(255, 0, 0), 3);
  RCLCPP_INFO(this->get_logger(), "[x: %d, y: %d, disp: %f]\n", x, y, disparity);
  cv::imwrite("one_point_disparity_left.jpeg", left_image);
  cv::imwrite("one_point_disparity_right.jpeg", right_image2);
}

void StereoNetNode::get_scaled_intrinsics(int src_width, int src_height,
                                          const cv::Rect &src_roi,
                                          bool src_roi_is_crop,
                                          int dst_width, int dst_height,
                                          float &scaled_cx, float &scaled_cy,
                                          float &scaled_fx, float &scaled_fy) const {
  const int calibration_width = camera_info_width_ > 0 ? camera_info_width_ : src_width;
  const int calibration_height = camera_info_height_ > 0 ? camera_info_height_ : src_height;
  if (calibration_width <= 0 || calibration_height <= 0 ||
      dst_width <= 0 || dst_height <= 0) {
    return;
  }

  const float roi_x = static_cast<float>(src_roi.width > 0 ? src_roi.x : 0);
  const float roi_y = static_cast<float>(src_roi.height > 0 ? src_roi.y : 0);
  const int roi_width = src_roi_is_crop && src_roi.width > 0 ? src_roi.width : calibration_width;
  const int roi_height = src_roi_is_crop && src_roi.height > 0 ? src_roi.height : calibration_height;
  const float scale_x = static_cast<float>(dst_width) /
                        static_cast<float>(roi_width);
  const float scale_y = static_cast<float>(dst_height) /
                        static_cast<float>(roi_height);
  scaled_cx = (camera_cx - roi_x) * scale_x;
  scaled_cy = (camera_cy - roi_y) * scale_y;
  scaled_fx = camera_fx * scale_x;
  scaled_fy = camera_fy * scale_y;
}

void StereoNetNode::convert_depth(pub_data_t &pub_raw_data) {
  int img_origin_width, img_origin_height;
  const cv::Mat &image = pub_raw_data.left_sub_img.image;
  //std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  //std::cout << "width: " << image.cols << " height: " << image.rows << std::endl;

  std::vector<float> &points = pub_raw_data.points;
  std::vector<float> &image_size_points = pub_raw_data.image_size_points;
  cv::Mat &depth_img = pub_raw_data.depth_img;
  cv::Mat &model_depth_img = pub_raw_data.model_depth_img;
  img_origin_width = pub_raw_data.left_sub_img.origin_width;
  img_origin_height = pub_raw_data.left_sub_img.origin_height;
  //std::cout << "img_origin_width: " << img_origin_width << " img_origin_height: " << img_origin_height << std::endl;
  model_depth_img.create(depth_h_, depth_w_, CV_16UC1);
  //std::cout << "depth_w_: " << depth_w_ << " depth_h_: " << depth_h_ << std::endl;
  uint16_t *depth_data = (uint16_t *)model_depth_img.data;
  float depth_cx = camera_cx;
  float depth_cy = camera_cy;
  float depth_fx = camera_fx;
  float depth_fy = camera_fy;
  get_scaled_intrinsics(img_origin_width, img_origin_height,
                        pub_raw_data.left_sub_img.model_roi,
                        pub_raw_data.left_sub_img.model_roi_is_crop,
                        depth_w_, depth_h_,
                        depth_cx, depth_cy, depth_fx, depth_fy);
  float factor = 1000 * (depth_fx * base_line);
  // std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  // std::cout << "camera_fx: " << camera_fx << " base_line: " << base_line << std::endl;
  const uint32_t num_pixels = std::min<uint32_t>(
      points.size(), static_cast<uint32_t>(depth_w_ * depth_h_));
  if (num_pixels < static_cast<uint32_t>(depth_w_ * depth_h_)) {
    model_depth_img.setTo(cv::Scalar(0));
  }
  constexpr float kMaxValidDepthMm =
      static_cast<float>(std::numeric_limits<uint16_t>::max() - 1);
  const float min_valid_depth_mm =
      depth_need_filter_ ? std::max(0.0F, min_valid_depth_m_ * 1000.0F) : 0.0F;
  const float max_valid_depth_mm =
      depth_need_filter_ && max_valid_depth_m_ > 0.0F
          ? std::min(max_valid_depth_m_ * 1000.0F, kMaxValidDepthMm)
          : kMaxValidDepthMm;
  for (uint32_t i = 0; i < num_pixels; ++i) {
    const float corrected_disparity =
        points[i] * disparity_scale_ + disparity_offset_;
    if (corrected_disparity > 0.0F) {
      const float raw_depth_mm = factor / corrected_disparity;
      const float corrected_depth_mm =
          raw_depth_mm * depth_scale_ + depth_offset_mm_;
      if (std::isfinite(corrected_depth_mm) &&
          corrected_depth_mm >= min_valid_depth_mm &&
          corrected_depth_mm <= max_valid_depth_mm) {
        depth_data[i] = static_cast<uint16_t>(
            std::clamp(corrected_depth_mm, 0.0F, kMaxValidDepthMm));
      } else {
        depth_data[i] = 0;
      }
    } else {
      depth_data[i] = 0;
    }
  }
  if (depth_need_filter_ && depth_median_filter_size_ >= 3) {
    int kernel_size = std::clamp(depth_median_filter_size_, 3, 5);
    if (kernel_size % 2 == 0) {
      ++kernel_size;
    }
    cv::Mat filtered_depth;
    cv::medianBlur(model_depth_img, filtered_depth, kernel_size);
    model_depth_img = filtered_depth;
  }

  const bool need_full_size_depth =
      depth_image_pub_->get_subscription_count() > 0 ||
      visual_image_pub_->get_subscription_count() > 0 ||
      save_image_all_;
  const bool need_full_size_points = save_image_all_;

  if (img_origin_width != depth_w_ || img_origin_height != depth_h_) {
    if (need_full_size_depth) {
      if (pub_raw_data.left_sub_img.model_roi_is_crop) {
        depth_img = cv::Mat::zeros(img_origin_height, img_origin_width, CV_16UC1);
        const cv::Rect roi = pub_raw_data.left_sub_img.model_roi &
                             cv::Rect(0, 0, img_origin_width, img_origin_height);
        if (roi.size() == model_depth_img.size()) {
          model_depth_img.copyTo(depth_img(roi));
        }
      } else {
        cv::resize(model_depth_img, depth_img,
                   cv::Size(img_origin_width, img_origin_height), 0, 0,
                   cv::INTER_NEAREST);
      }
    } else {
      depth_img = model_depth_img;
    }

    if (need_full_size_points) {
      image_size_points.resize(img_origin_width * img_origin_height);
      cv::Mat image_size_points_mat(img_origin_height, img_origin_width,
                                    CV_32FC1, image_size_points.data());
      cv::Mat points_mat(depth_h_, depth_w_, CV_32FC1, points.data());
      if (pub_raw_data.left_sub_img.model_roi_is_crop) {
        image_size_points_mat.setTo(0.0F);
        const cv::Rect roi = pub_raw_data.left_sub_img.model_roi &
                             cv::Rect(0, 0, img_origin_width, img_origin_height);
        if (roi.size() == points_mat.size()) {
          points_mat.copyTo(image_size_points_mat(roi));
        }
      } else {
        cv::resize(points_mat, image_size_points_mat,
                   cv::Size(img_origin_width, img_origin_height));
      }
    } else {
      image_size_points.clear();
    }
  } else {
    depth_img = model_depth_img;
    if (need_full_size_points) {
      image_size_points = points;
    } else {
      image_size_points.clear();
    }
  }

//  float32x4_t zero_vec = vdupq_n_f32(0.01f);
//  float32x4_t factor_vector = vdupq_n_f32(factor);
//  for (uint32_t i = 0; i < num_pixels; i += 4) {
//    float32x4_t points_vec = vmaxq_f32(vld1q_f32(&points[i]), zero_vec);
//    float32x4_t depth_vec = vdivq_f32(factor_vector, points_vec);
//    uint16x4_t depth_int16_vec = vmovn_u32(vcvtq_u32_f32(depth_vec));
//    vst1_u16(&depth_data[i], depth_int16_vec);
//  }
}

void StereoNetNode::pub_func(pub_data_t &pub_raw_data) {
  int ret = 0;
  {
    ScopeProcessTime t("convert to depth");
    convert_depth(pub_raw_data);
  }
  {
    ScopeProcessTime t("pub_visual");
    ret = pub_visual_image(pub_raw_data);
  }
  {
    ScopeProcessTime t("pub_depth_image");
    ret = pub_depth_image(pub_raw_data);
  }
  {
    ScopeProcessTime t("pub_pointcloud2");
    ret = pub_pointcloud2(pub_raw_data);
  }
  {
    ScopeProcessTime t("pub_rectified");
    ret = pub_rectified_image(pub_raw_data);
  }

  if (ret != 0) {
    RCLCPP_ERROR(this->get_logger(), "pub failed, ret: %d", ret);
  }
}

int StereoNetNode::start() {
  int ret = 0;
  if (is_running_) return 0;
  stereonet_process_ = std::make_shared<StereonetProcess>();
  ret = stereonet_process_->stereonet_init(stereonet_model_file_path_, max_disp_, postprocess_, uncertainty_th_);
  if (ret != 0) {
    RCLCPP_FATAL(this->get_logger(), "stereonet model init failed");
    stereonet_process_ = nullptr;
    return ret;
  } else {
    RCLCPP_INFO(this->get_logger(), "stereonet model init successed");
  }
  stereonet_process_->get_input_width_height(model_input_w_, model_input_h_);
  stereonet_process_->get_depth_width_height(depth_w_, depth_h_);
  camera_config_parse(stereo_calib_file_path_,
                      model_input_w_, model_input_h_);
  RCLCPP_WARN(this->get_logger(), "\033[31m=> rectified fx: %f, fy: %f, cx: %f, cy: %f, base_line: :%f\033[0m", camera_fx, camera_fy, camera_cx, camera_cy, base_line);
  compare_visual_ = cv::Mat::zeros(cv::Size(depth_w_, depth_h_ * 2), CV_8UC3);
  // std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;

  is_running_ = true;
  work_thread_.emplace_back(std::make_shared<std::thread>(
      [this] { inference_func(); }));
  // work_thread_.emplace_back(std::make_shared<std::thread>(
  //     [this] { inference_func(); }));

  return 0;
}

int StereoNetNode::stop() {
  if (!is_running_) return 0;
  is_running_ = false;
  for (auto &t : work_thread_) {
    t->join();
  }
  work_thread_.clear();
  if (stereonet_process_) {
    stereonet_process_->stereonet_deinit();
    stereonet_process_ = nullptr;
  }
  return 0;
}

void StereoNetNode::camera_config_parse(const std::string &file_path,
                                        int model_input_w, int model_input_h) {
  int i = 0;
  cv::FileStorage fs(file_path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    RCLCPP_WARN_STREAM(this->get_logger(), "Failed to open " << file_path);
    return;
  }

  do {
    std::string stereo_no = "stereo" + std::to_string(i++);
    if (!fs[stereo_no].empty()) {
      RCLCPP_WARN_STREAM(this->get_logger(), "Add StereoRectify Instance: " << stereo_no);
      stereo_rectify_list_.emplace_back(std::make_shared<StereoRectify>(
          fs[stereo_no], model_input_w, model_input_h));
    } else {
      break;
    }
  } while(true);

  if (need_rectify_) {
    stereo_rectify_list_.back()->GetIntrinsic(camera_cx, camera_cy, camera_fx, camera_fy, base_line);
    RCLCPP_WARN(this->get_logger(), "rectified fx: %f, fy: %f, cx: %f, cy: %f, base_line: :%f",
                camera_fx, camera_fy, camera_cx, camera_cy, base_line);
  }

  fs.release();
}

void StereoNetNode::parameter_configuration() {
  // std::cout << "Debug: " << "File: " << __FILE__  << " | Function: " << __FUNCTION__<< " | Line: " << __LINE__ << std::endl;
  this->declare_parameter("camera_cx", 479.5f);
  this->get_parameter("camera_cx", camera_cx);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_cx: " << camera_cx);

  this->declare_parameter("camera_fx", 450.0f);
  this->get_parameter("camera_fx", camera_fx);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_fx: " << camera_fx);

  this->declare_parameter("camera_cy", 269.5f);
  this->get_parameter("camera_cy", camera_cy);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_cy: " << camera_cy);

  this->declare_parameter("camera_fy", 450.0f);
  this->get_parameter("camera_fy", camera_fy);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_fy: " << camera_fy);

  this->declare_parameter("need_rectify", false);
  this->get_parameter("need_rectify", need_rectify_);
  RCLCPP_INFO_STREAM(this->get_logger(), "need_rectify: " << need_rectify_);

  this->declare_parameter("need_pcl_filter", false);
  this->get_parameter("need_pcl_filter", need_pcl_filter_);
  RCLCPP_INFO_STREAM(this->get_logger(), "need_pcl_filter: " << need_pcl_filter_);

  this->declare_parameter("save_image", false);
  this->get_parameter("save_image", save_image_);
  RCLCPP_INFO_STREAM(this->get_logger(), "save_image: " << save_image_);

  this->declare_parameter("save_image_all", false);
  this->get_parameter("save_image_all", save_image_all_);
  RCLCPP_INFO_STREAM(this->get_logger(), "save_image_all: " << save_image_all_);

  this->declare_parameter("save_image_dir", save_image_dir_);
  this->get_parameter("save_image_dir", save_image_dir_);
  RCLCPP_INFO_STREAM(this->get_logger(), "save_image_dir: " << save_image_dir_);

  this->declare_parameter("save_freq", 1);
  this->get_parameter("save_freq", save_freq_);
  RCLCPP_INFO_STREAM(this->get_logger(), "save_freq: " << save_freq_);

  this->declare_parameter("save_image_to_nv12", false);
  this->get_parameter("save_image_to_nv12", save_image_to_nv12_);
  RCLCPP_INFO_STREAM(this->get_logger(), "save_image_to_nv12: " << save_image_to_nv12_);
  this->declare_parameter("postprocess", "v1");
  this->get_parameter("postprocess", postprocess_);
  RCLCPP_INFO_STREAM(this->get_logger(), "postprocess: " << postprocess_);

  this->declare_parameter("base_line", 0.1f);
  this->get_parameter("base_line", base_line);
  RCLCPP_INFO_STREAM(this->get_logger(), "base_line: " << base_line);

  this->declare_parameter("stereonet_model_file_path", "./config/model.hbm");
  this->get_parameter("stereonet_model_file_path", stereonet_model_file_path_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stereonet_model_file_path: " << stereonet_model_file_path_);

  this->declare_parameter("stereo_calib_file_path", "./config/stereo.yaml");
  this->get_parameter("stereo_calib_file_path", stereo_calib_file_path_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stereo_calib_file_path: " << stereo_calib_file_path_);

  this->declare_parameter("stereo_image_topic", "/stereo_image");
  this->get_parameter("stereo_image_topic", stereo_image_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stereo_image_topic: " << stereo_image_topic_);

  use_combined_stereo_topic_ = this->declare_parameter("use_combined_stereo_topic",
                                                       use_combined_stereo_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "use_combined_stereo_topic: "
                                            << use_combined_stereo_topic_);

  use_separate_image_topics_ = this->declare_parameter("use_separate_image_topics",
                                                       use_separate_image_topics_);
  RCLCPP_INFO_STREAM(this->get_logger(), "use_separate_image_topics: "
                                            << use_separate_image_topics_);

  use_compressed_image_topics_ = this->declare_parameter("use_compressed_image_topics",
                                                        use_compressed_image_topics_);
  RCLCPP_INFO_STREAM(this->get_logger(), "use_compressed_image_topics: "
                                            << use_compressed_image_topics_);

  wait_for_camera_info_ = this->declare_parameter("wait_for_camera_info",
                                                  wait_for_camera_info_);
  RCLCPP_INFO_STREAM(this->get_logger(), "wait_for_camera_info: "
                                            << wait_for_camera_info_);

  this->declare_parameter("left_image_topic",
                          "/camera_sensors/rotation/sc132gs/left/image_rect");
  this->get_parameter("left_image_topic", left_image_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "left_image_topic: " << left_image_topic_);

  this->declare_parameter("right_image_topic",
                          "/camera_sensors/rotation/sc132gs/right/image_rect");
  this->get_parameter("right_image_topic", right_image_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "right_image_topic: " << right_image_topic_);

  this->declare_parameter("left_compressed_image_topic",
                          "/camera_sensors/rotation/sc132gs/left/image_rect/compressed");
  this->get_parameter("left_compressed_image_topic", left_compressed_image_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "left_compressed_image_topic: "
                                            << left_compressed_image_topic_);

  this->declare_parameter("right_compressed_image_topic",
                          "/camera_sensors/rotation/sc132gs/right/image_rect/compressed");
  this->get_parameter("right_compressed_image_topic", right_compressed_image_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "right_compressed_image_topic: "
                                            << right_compressed_image_topic_);

  stereo_pair_time_tolerance_sec_ = this->declare_parameter(
      "stereo_pair_time_tolerance_sec", stereo_pair_time_tolerance_sec_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stereo_pair_time_tolerance_sec: "
                                            << stereo_pair_time_tolerance_sec_);

  camera_info_width_ = this->declare_parameter("camera_info_width",
                                               camera_info_width_);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_info_width: "
                                            << camera_info_width_);

  camera_info_height_ = this->declare_parameter("camera_info_height",
                                                camera_info_height_);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_info_height: "
                                            << camera_info_height_);

  disparity_scale_ = this->declare_parameter("disparity_scale",
                                             disparity_scale_);
  RCLCPP_INFO_STREAM(this->get_logger(), "disparity_scale: "
                                            << disparity_scale_);

  disparity_offset_ = this->declare_parameter("disparity_offset",
                                              disparity_offset_);
  RCLCPP_INFO_STREAM(this->get_logger(), "disparity_offset: "
                                            << disparity_offset_);

  depth_scale_ = this->declare_parameter("depth_scale", depth_scale_);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_scale: " << depth_scale_);

  depth_offset_mm_ = this->declare_parameter("depth_offset_mm",
                                             depth_offset_mm_);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_offset_mm: "
                                            << depth_offset_mm_);

  this->declare_parameter("camera_info_topic", "/camera_right_info");
  this->get_parameter("camera_info_topic", camera_info_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "camera_info_topic: " << camera_info_topic_);

  this->declare_parameter("left_camera_info_topic",
                          "/camera_sensors/rotation/sc132gs/left/camera_info");
  this->get_parameter("left_camera_info_topic", left_camera_info_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "left_camera_info_topic: "
                                            << left_camera_info_topic_);

  this->declare_parameter("right_camera_info_topic",
                          "/camera_sensors/rotation/sc132gs/right/camera_info");
  this->get_parameter("right_camera_info_topic", right_camera_info_topic_);
  RCLCPP_INFO_STREAM(this->get_logger(), "right_camera_info_topic: "
                                            << right_camera_info_topic_);

  this->declare_parameter("local_image_path", "./config/");
  this->get_parameter("local_image_path", local_image_path_);
  RCLCPP_INFO_STREAM(this->get_logger(), "local_image_path_: " << local_image_path_);

  this->declare_parameter("height_min", -0.2);
  this->get_parameter("height_min", height_min_);
  RCLCPP_INFO_STREAM(this->get_logger(), "height_min_: " << height_min_);

  this->declare_parameter("height_max", 1.f);
  this->get_parameter("height_max", height_max_);
  RCLCPP_INFO_STREAM(this->get_logger(), "height_max: " << height_max_);

  this->declare_parameter("stereo_combine_mode", stereo_combine_mode_);
  this->get_parameter("stereo_combine_mode", stereo_combine_mode_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stereo_combine_mode: " << stereo_combine_mode_);

  this->declare_parameter("leaf_size", leaf_size_);
  this->get_parameter("leaf_size", leaf_size_);
  RCLCPP_INFO_STREAM(this->get_logger(), "leaf_size: " << leaf_size_);

  this->declare_parameter("KMean", KMean_);
  this->get_parameter("KMean", KMean_);
  RCLCPP_INFO_STREAM(this->get_logger(), "KMean: " << KMean_);

  this->declare_parameter("stdv", stdv_);
  this->get_parameter("stdv", stdv_);
  RCLCPP_INFO_STREAM(this->get_logger(), "stdv: " << stdv_);

  this->declare_parameter("visual_beta", visual_beta_);
  this->get_parameter("visual_beta", visual_beta_);
  RCLCPP_INFO_STREAM(this->get_logger(), "visual_beta: " << visual_beta_);

  this->declare_parameter("alpha", visual_alpha_);
  this->get_parameter("alpha", visual_alpha_);
  RCLCPP_INFO_STREAM(this->get_logger(), "visual_alpha: " << visual_alpha_);

  this->declare_parameter("max_disp", max_disp_);
  this->get_parameter("max_disp", max_disp_);
  RCLCPP_INFO_STREAM(this->get_logger(), "max_disp: " << max_disp_);

  this->declare_parameter("rectify_bgr", pub_rectified_bgr_);
  this->get_parameter("rectify_bgr", pub_rectified_bgr_);
  RCLCPP_INFO_STREAM(this->get_logger(), "pub_rectified_bgr: " << pub_rectified_bgr_);

  this->declare_parameter("image_format", image_format_);
  this->get_parameter("image_format", image_format_);
  RCLCPP_INFO_STREAM(this->get_logger(), "image_format: " << image_format_);

  this->declare_parameter("image_sleep", image_inference_sleep_ms_);
  this->get_parameter("image_sleep", image_inference_sleep_ms_);
  RCLCPP_INFO_STREAM(this->get_logger(), "image_inference_sleep_ms: " << image_inference_sleep_ms_);

  std::string depth_type = "point";
  this->declare_parameter("depth_type", depth_type);
  this->get_parameter("depth_type", depth_type);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_type: " << depth_type);
  if (depth_type == "region") {
    depth_type_point_ = false;
  }

  render_type_ = this->declare_parameter("render_type", render_type_);
  if (render_type_ < 0 || render_type_ >= 3) {
    render_type_ = 0;
  }
  RCLCPP_INFO_STREAM(this->get_logger(), "render_type: " << render_type_);

  render_need_filter_ = this->declare_parameter("render_need_filter", render_need_filter_);
  RCLCPP_INFO_STREAM(this->get_logger(), "render_need_filter: " << render_need_filter_);

  render_max_depth_ = this->declare_parameter("render_max_depth", render_max_depth_);
  RCLCPP_INFO_STREAM(this->get_logger(), "render_max_depth: " << render_max_depth_);

  depth_need_filter_ = this->declare_parameter("depth_need_filter", depth_need_filter_);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_need_filter: " << depth_need_filter_);

  min_valid_depth_m_ = this->declare_parameter("min_valid_depth_m", min_valid_depth_m_);
  RCLCPP_INFO_STREAM(this->get_logger(), "min_valid_depth_m: " << min_valid_depth_m_);

  max_valid_depth_m_ = this->declare_parameter("max_valid_depth_m", max_valid_depth_m_);
  RCLCPP_INFO_STREAM(this->get_logger(), "max_valid_depth_m: " << max_valid_depth_m_);

  depth_median_filter_size_ = this->declare_parameter(
      "depth_median_filter_size", depth_median_filter_size_);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_median_filter_size: "
                                            << depth_median_filter_size_);

  pc_max_depth_ = this->declare_parameter("pc_max_depth", pc_max_depth_);
  RCLCPP_INFO_STREAM(this->get_logger(), "pc_max_depth: " << pc_max_depth_);
  
  uncertainty_th_ = this->declare_parameter("uncertainty_th", uncertainty_th_);
  RCLCPP_INFO_STREAM(this->get_logger(), "uncertainty_th: " << uncertainty_th_);
}

void StereoNetNode::inference_by_usb_camera() {
/*
  cv::VideoCapture *capture = nullptr;
  cv::Mat stereo_img, left_img, right_img;
  cv::Rect right_rect(0, 0, 640, 360),
           left_rect(0, 360, 640, 360);
  uint64_t current_ts;

  capture = new cv::VideoCapture("/dev/video0");
  assert(capture != nullptr);
  int fps = capture->get(cv::CAP_PROP_FPS);
  int width = capture->get(cv::CAP_PROP_FRAME_WIDTH);
  int height = capture->get(cv::CAP_PROP_FRAME_HEIGHT);

  RCLCPP_INFO(this->get_logger(),
      "usb camera fps: %d, width: %d, height: %d",
      fps, width, height);

  while (rclcpp::ok()) {
    if (capture->grab()) {
      current_ts = std::chrono::high_resolution_clock::now().time_since_epoch().count();
      capture->retrieve(stereo_img);
      left_img = stereo_img(left_rect);
      right_img = stereo_img(right_rect);
      inference_data_t inference_data = std::make_tuple(left_img, right_img);
      inference(inference_data);
    }
  }
  delete capture;
*/
}

int get_image(const std::string &image_path,
              cv::Mat &left_img, cv::Mat &right_img, int64_t &ts,
              const std::string &image_format) {
  static uint32_t i_num = 0;
  std::stringstream iss;
  std::string image_seq;
  iss << std::setw(6) << std::setfill('0') << i_num++;
  image_seq = iss.str();
  std::string left_img_path = image_path + "/left" + image_seq + "." + image_format;
  std::string right_img_path = image_path + "/right"+ image_seq + "." + image_format;
  left_img = cv::imread(left_img_path);
  right_img = cv::imread(right_img_path);
  ts = 0;
  if (left_img.empty() || right_img.empty()) {
    RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "=> left_img_path: " << left_img_path << ", right_img_path: " << right_img_path << " not existed!");
    i_num = 0;
    return -1;
  }
  RCLCPP_INFO_STREAM(rclcpp::get_logger(""), "=> left_img_path: " << left_img_path << ", right_img_path: " << right_img_path);
  return 0;
}

void get_image_file_list(const std::string &image_path,
                         std::vector<std::string> &file_names) {
  DIR *pDir;
  struct dirent *ptr;
  if (!(pDir = opendir(image_path.c_str()))) {
    RCLCPP_ERROR(rclcpp::get_logger(""),
                 "image path is not existed: %s ", image_path.c_str());
    return;
  }
  while ((ptr = readdir(pDir)) != 0) {
    if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0) {
      std::string file_name = ptr->d_name;
      size_t lastDot = file_name.find_last_of('.');
      if (lastDot != std::string::npos) {
        auto extension = file_name.substr(lastDot + 1);
        std::transform(extension.begin(),
                       extension.end(), extension.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        if (extension == "png" ||
            extension == "jpg" || extension == "jpeg") {
          file_names.push_back(file_name);
        }
      }
    }
  }
  sort(file_names.begin(), file_names.end());
  closedir(pDir);
}

int get_image2(const std::string &image_path, cv::Mat &left_img,
               cv::Mat &right_img, int64_t &ts, const std::string &image_format) {
  static std::vector<std::string> left_file_names, right_file_names;
  static uint32_t i_num = 0;
  if (i_num == 0) {
    get_image_file_list(image_path + "/cam0/data/", left_file_names);
    get_image_file_list(image_path + "/cam1/data/", right_file_names);
  }
  if (i_num < left_file_names.size()) {
    std::string file_name;
    size_t lastDot = left_file_names[i_num].find_last_of('.');
    // 分离文件名和后缀
    if (lastDot == std::string::npos) {
      file_name = left_file_names[i_num];
    } else {
      file_name = left_file_names[i_num].substr(0, lastDot);
    }
    ts = std::atoll(file_name.c_str());
    left_img = cv::imread(image_path + "/cam0/data/" + left_file_names[i_num]);
    right_img = cv::imread(image_path + "/cam1/data/"+ right_file_names[i_num]);
    i_num++;
    return 0;
  }
  i_num = 0;
  return -1;
}

void StereoNetNode::inference_by_image() {
  std_msgs::msg::Header image_header;
  sub_image left_sub_img, right_sub_img;
  int64_t ts;
  while (rclcpp::ok()) {
    if (inference_que_.size() > 5) {
      RCLCPP_WARN_THROTTLE(this->get_logger(),
                           *this->get_clock(), 2000, "inference que is full!");
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    if (-1 == get_image(local_image_path_, left_sub_img.image,
        right_sub_img.image, ts, image_format_)) {   
//    if (-1 == get_image2(local_image_path_, left_sub_img.image,
//                         right_sub_img.image, ts, image_format_)) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(image_inference_sleep_ms_));
    image_header.frame_id =  "default_cam";
    if (ts != 0) {
      image_header.stamp = rclcpp::Time(ts);
    } else {
      image_header.stamp = this->now();
    }
    left_sub_img.image_type = sub_image_type::BGR;
    right_sub_img.image_type = sub_image_type::BGR;
    left_sub_img.header = image_header;
    right_sub_img.header = image_header;
    left_sub_img.origin_height = left_sub_img.image.rows;
    left_sub_img.origin_width = left_sub_img.image.cols;
    right_sub_img.origin_height = right_sub_img.image.rows;
    right_sub_img.origin_width = right_sub_img.image.cols;
    inference_que_.put({left_sub_img, right_sub_img});
  }
}

void StereoNetNode::pub_sub_configuration() {
  auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
  auto compressed_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

  if (use_combined_stereo_topic_) {
    stereo_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        stereo_image_topic_, sensor_qos,
        std::bind(&StereoNetNode::stereo_image_cb, this, std::placeholders::_1));
    RCLCPP_INFO_STREAM(this->get_logger(), "subscribe combined stereo image: "
                                              << stereo_image_topic_);
  }

  if (use_separate_image_topics_) {
    left_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        left_image_topic_, sensor_qos,
        std::bind(&StereoNetNode::left_image_cb, this, std::placeholders::_1));
    right_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        right_image_topic_, sensor_qos,
        std::bind(&StereoNetNode::right_image_cb, this, std::placeholders::_1));
    RCLCPP_INFO_STREAM(this->get_logger(), "subscribe left/right images: "
                                              << left_image_topic_ << ", "
                                              << right_image_topic_);
  }

  if (use_compressed_image_topics_) {
    left_compressed_image_sub_ =
        this->create_subscription<sensor_msgs::msg::CompressedImage>(
            left_compressed_image_topic_, compressed_qos,
            std::bind(&StereoNetNode::left_compressed_image_cb, this,
                      std::placeholders::_1));
    right_compressed_image_sub_ =
        this->create_subscription<sensor_msgs::msg::CompressedImage>(
            right_compressed_image_topic_, compressed_qos,
            std::bind(&StereoNetNode::right_compressed_image_cb, this,
                      std::placeholders::_1));
    RCLCPP_INFO_STREAM(this->get_logger(), "subscribe left/right compressed images: "
                                              << left_compressed_image_topic_ << ", "
                                              << right_compressed_image_topic_);
  }

  if (!use_combined_stereo_topic_ && !use_separate_image_topics_ &&
      !use_compressed_image_topics_) {
    RCLCPP_WARN(this->get_logger(),
                "no stereo image input is enabled; enable one of use_combined_stereo_topic, "
                "use_separate_image_topics, or use_compressed_image_topics");
  }

  camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, 10,
    std::bind(&StereoNetNode::camera_info_cb, this, std::placeholders::_1)
  );

  left_camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      left_camera_info_topic_, 10,
      std::bind(&StereoNetNode::left_camera_info_cb, this, std::placeholders::_1));

  right_camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      right_camera_info_topic_, 10,
      std::bind(&StereoNetNode::right_camera_info_cb, this, std::placeholders::_1));

  pointcloud2_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/stereonet_pointcloud2", 10);

  depth_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "~/stereonet_depth", 10);

  visual_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "~/stereonet_visual", 10);

  rectified_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      rectified_image_topic_, 10);

  rectified_right_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      rectified_right_image_topic_, 10);

  depth_compare = false;
  std::string compare_depth_topic = "~/stereonet_depth";
  std::string visual_topic = "~/stereonet_visual";
  std::string compare_image_topic = "~/rectified_image";

  depth_compare = this->declare_parameter("depth_compare", depth_compare);
  RCLCPP_INFO_STREAM(this->get_logger(), "depth_compare: " << depth_compare);

  compare_depth_topic = this->declare_parameter("compare_depth_topic", compare_depth_topic);
  RCLCPP_INFO_STREAM(this->get_logger(), "compare_depth_topic: " << compare_depth_topic);

  visual_topic = this->declare_parameter("visual_topic", visual_topic);
  RCLCPP_INFO_STREAM(this->get_logger(), "visual_topic: " << visual_topic);

  compare_image_topic = this->declare_parameter("compare_image_topic", compare_image_topic);
  RCLCPP_INFO_STREAM(this->get_logger(), "compare_image_topic: " << compare_image_topic);

  if (depth_compare) {
    depth_subscriber_.subscribe(this, compare_depth_topic);
    //color_subscriber_.subscribe(this, visual_topic);
    compare_left_subscriber_.subscribe(this, compare_image_topic);

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10),
        depth_subscriber_,
        //color_subscriber_,
        compare_left_subscriber_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.1));
    sync_->registerCallback(std::bind(&StereoNetNode::sync_callback,
                                      this, std::placeholders::_1,
        //std::placeholders::_2,
                                      std::placeholders::_2
    ));

    compare_visual_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "~/compare_stereonet_visual", 10);

/*
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    qos.reliability(rclcpp::ReliabilityPolicy::Reliable);
    qos.durability(rclcpp::DurabilityPolicy::TransientLocal);

     depth_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
       compare_depth_topic, qos,
       std::bind(&StereoNetNode::d_callback, this, std::placeholders::_1));


     compare_left_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
       compare_image_topic, qos,
       std::bind(&StereoNetNode::c_callback, this, std::placeholders::_1));
      */
  }
}


void StereoNetNode::d_callback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr &msg) {
  std::cout << "d cb" << std::endl;

}

void StereoNetNode::c_callback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr &msg) {
  std::cout << "c cb" << std::endl;

}

void StereoNetNode::sync_callback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr &depth_msg,
    //const sensor_msgs::msg::Image::ConstSharedPtr &color_msg,
                                  const sensor_msgs::msg::CompressedImage::ConstSharedPtr &rs_msg) {
  sensor_msgs::msg::Image visual_image_msg;
  cv_bridge::CvImage img_bridge;

  const float fx_bl = 37050;
  int width, height;
  std::vector<unsigned char> compressed_data(depth_msg->data.begin() + 12, depth_msg->data.end());
  cv::Mat depth_image = cv::imdecode(compressed_data, cv::IMREAD_UNCHANGED);
  //  cv::Mat depth_image = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::MONO16)->image;
  cv::Mat rs_image = cv_bridge::toCvCopy(rs_msg, sensor_msgs::image_encodings::BGR8)->image;
  width = depth_w_;
  height = depth_h_;

  if (depth_image.empty() || rs_image.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to decode compressed image");
    return;
  }

  if (depth_image.cols != width || depth_image.rows != height) {
    cv::resize(depth_image, depth_image, cv::Size(width, height));
  }
  if (rs_image.cols != width || rs_image.rows != height) {
    cv::resize(rs_image, rs_image, cv::Size(width, height));
  }

  cv::Mat dis_image = fx_bl / depth_image;
  dis_image.convertTo(dis_image, CV_8U);
  cv::applyColorMap(dis_image, dis_image,userColor_);

  int step_num = 6;
  int x_step = width / step_num;
  int y_step = height / step_num;

  for (int i = 1; i < step_num; i++) {
    for (int j = 1; j < step_num; j++) {
      cv::line(rs_image, cv::Point2i(0, i * y_step),
               cv::Point2i(width, i * y_step),
               cv::Scalar(255, 255, 255), 1);
      cv::line(rs_image, cv::Point2i(j * x_step, 0),
               cv::Point2i(j * x_step, height),
               cv::Scalar(255, 255, 255), 1);

      cv::line(dis_image, cv::Point2i(0, i * y_step),
               cv::Point2i(width, i * y_step),
               cv::Scalar(255, 255, 255), 1);
      cv::line(dis_image, cv::Point2i(j * x_step, 0),
               cv::Point2i(j * x_step, height),
               cv::Scalar(255, 255, 255), 1);
      uint16_t Z = depth_image.at<uint16_t>(i * y_step, j * x_step);
      double distance = static_cast<double>(Z) / 1000.0;
      std::ostringstream ss;
      ss << std::fixed << std::setprecision(2) << distance << "m";

      cv::putText(rs_image, ss.str(), cv::Point2i(j * x_step + 3,
                                                  i * y_step - 3),
                  cv::FONT_HERSHEY_SIMPLEX, 1,
                  cv::Scalar(255, 255, 255), 2);

      cv::putText(dis_image, ss.str(), cv::Point2i(j * x_step + 3,
                                                   i * y_step - 3),
                  cv::FONT_HERSHEY_SIMPLEX, 1,
                  cv::Scalar(255, 255, 255), 2);

    }
  }

  cv::putText(rs_image, "realsense", cv::Point2i( 3, 38),
              cv::FONT_HERSHEY_SIMPLEX, 1.5,
              cv::Scalar(0, 255, 0), 3);

  cv::putText(dis_image, "relasense-depth", cv::Point2i(3, 38),
              cv::FONT_HERSHEY_SIMPLEX, 1.5,
              cv::Scalar(0, 255, 0), 3);

  {
    std::lock_guard<std::mutex> lck(compare_visual_mtx_);
    cv::vconcat(rs_image, dis_image, compare_visual_);
  }
}

void StereoNetNode::camera_info_cb(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg) {
  camera_fx = camera_info_msg->p[0];
  camera_fy = camera_info_msg->p[5];
  camera_cx = camera_info_msg->p[2];
  camera_cy = camera_info_msg->p[6];
  if (camera_info_msg->width > 0 && camera_info_msg->height > 0) {
    camera_info_width_ = static_cast<int>(camera_info_msg->width);
    camera_info_height_ = static_cast<int>(camera_info_msg->height);
  }
  if (camera_fx != 0.0F && camera_info_msg->p[3] != 0.0) {
    base_line = std::abs(static_cast<float>(camera_info_msg->p[3] / camera_fx));
  }
  camera_info_received_ = true;

  RCLCPP_WARN_ONCE(this->get_logger(), "\033[31m=> sub rectified fx: %f, fy: %f, cx: %f, cy: %f, base_line: :%f, calib_size: [%d, %d]\033[0m", camera_fx, camera_fy, camera_cx, camera_cy, base_line, camera_info_width_, camera_info_height_);
}

void StereoNetNode::left_camera_info_cb(
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg) {
  left_camera_projection_ = camera_info_msg->p;
  left_camera_info_width_ = static_cast<int>(camera_info_msg->width);
  left_camera_info_height_ = static_cast<int>(camera_info_msg->height);
  left_camera_info_received_ = true;
  update_stereo_camera_info();
}

void StereoNetNode::right_camera_info_cb(
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg) {
  right_camera_projection_ = camera_info_msg->p;
  right_camera_info_width_ = static_cast<int>(camera_info_msg->width);
  right_camera_info_height_ = static_cast<int>(camera_info_msg->height);
  right_camera_info_received_ = true;
  update_stereo_camera_info();
}

void StereoNetNode::update_stereo_camera_info() {
  if (!left_camera_info_received_ || !right_camera_info_received_) {
    return;
  }

  if (left_camera_projection_[0] == 0.0 || left_camera_projection_[5] == 0.0) {
    RCLCPP_WARN(this->get_logger(), "invalid left CameraInfo projection matrix");
    return;
  }

  camera_fx = static_cast<float>(left_camera_projection_[0]);
  camera_fy = static_cast<float>(left_camera_projection_[5]);
  camera_cx = static_cast<float>(left_camera_projection_[2]);
  camera_cy = static_cast<float>(left_camera_projection_[6]);
  if (left_camera_info_width_ > 0 && left_camera_info_height_ > 0) {
    camera_info_width_ = left_camera_info_width_;
    camera_info_height_ = left_camera_info_height_;
  }
  base_line = std::abs(static_cast<float>(
      (right_camera_projection_[3] - left_camera_projection_[3]) /
      left_camera_projection_[0]));

  RCLCPP_WARN_ONCE(this->get_logger(),
                   "\033[31m=> sub stereo info fx: %f, fy: %f, cx: %f, cy: %f, base_line: %f, calib_size: [%d, %d]\033[0m",
                   camera_fx, camera_fy, camera_cx, camera_cy, base_line,
                   camera_info_width_, camera_info_height_);
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(stereonet::StereoNetNode)
