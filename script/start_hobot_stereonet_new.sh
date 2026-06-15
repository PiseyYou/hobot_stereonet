#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="$(cd "${PKG_DIR}/../.." && pwd)"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${WS_DIR}/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" &&
      -f /opt/ros/fastdds.xml ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/ros/fastdds.xml
fi

STEREO_IMAGE_TOPIC="${STEREO_IMAGE_TOPIC:-/image_combine_raw}"
STEREO_COMBINE_MODE="${STEREO_COMBINE_MODE:-1}"
USE_COMBINED_STEREO_TOPIC="${USE_COMBINED_STEREO_TOPIC:-False}"
USE_SEPARATE_IMAGE_TOPICS="${USE_SEPARATE_IMAGE_TOPICS:-False}"
USE_COMPRESSED_IMAGE_TOPICS="${USE_COMPRESSED_IMAGE_TOPICS:-True}"
WAIT_FOR_CAMERA_INFO="${WAIT_FOR_CAMERA_INFO:-True}"
LEFT_IMAGE_TOPIC="${LEFT_IMAGE_TOPIC:-/camera_sensors/rotation/sc132gs/left/image_rect}"
RIGHT_IMAGE_TOPIC="${RIGHT_IMAGE_TOPIC:-/camera_sensors/rotation/sc132gs/right/image_rect}"
LEFT_COMPRESSED_IMAGE_TOPIC="${LEFT_COMPRESSED_IMAGE_TOPIC:-/camera_sensors/rotation/sc132gs/left/image_rect/compressed}"
RIGHT_COMPRESSED_IMAGE_TOPIC="${RIGHT_COMPRESSED_IMAGE_TOPIC:-/camera_sensors/rotation/sc132gs/right/image_rect/compressed}"
LEFT_CAMERA_INFO_TOPIC="${LEFT_CAMERA_INFO_TOPIC:-/camera_sensors/rotation/sc132gs/left/camera_info}"
RIGHT_CAMERA_INFO_TOPIC="${RIGHT_CAMERA_INFO_TOPIC:-/camera_sensors/rotation/sc132gs/right/camera_info}"
CAMERA_INFO_TOPIC="${CAMERA_INFO_TOPIC:-/camera_right_info}"
STEREO_PAIR_TIME_TOLERANCE_SEC="${STEREO_PAIR_TIME_TOLERANCE_SEC:-0.20}"
NEED_RECTIFY="${NEED_RECTIFY:-False}"
RECTIFY_BGR="${RECTIFY_BGR:-False}"
USE_LOCAL_IMAGE="${USE_LOCAL_IMAGE:-False}"
LOCAL_IMAGE_PATH="${LOCAL_IMAGE_PATH:-${PKG_DIR}/data}"
STEREO_CALIB_FILE_PATH="${STEREO_CALIB_FILE_PATH:-${PKG_DIR}/config/stereo.yaml}"
STEREONET_MODEL_FILE_PATH="${STEREONET_MODEL_FILE_PATH:-${PKG_DIR}/config/x5baseplus_alldata_woIsaac.bin}"
CAMERA_FX="${CAMERA_FX:-527.1931}"
CAMERA_FY="${CAMERA_FY:-527.1931}"
CAMERA_CX="${CAMERA_CX:-659.710}"
CAMERA_CY="${CAMERA_CY:-360.584}"
CAMERA_INFO_WIDTH="${CAMERA_INFO_WIDTH:-1280}"
CAMERA_INFO_HEIGHT="${CAMERA_INFO_HEIGHT:-720}"
BASE_LINE="${BASE_LINE:-0.119893}"
LOG_LEVEL="${LOG_LEVEL:-info}"
POSTPROCESS="${POSTPROCESS:-v2}"
MAX_DISP="${MAX_DISP:-192}"
MIN_VALID_DEPTH_M="${MIN_VALID_DEPTH_M:-0.35}"
MAX_VALID_DEPTH_M="${MAX_VALID_DEPTH_M:-6.0}"
DEPTH_MEDIAN_FILTER_SIZE="${DEPTH_MEDIAN_FILTER_SIZE:-3}"
DEPTH_SCALE="${DEPTH_SCALE:-1.0}"
DEPTH_OFFSET_MM="${DEPTH_OFFSET_MM:-0.0}"
DISPARITY_SCALE="${DISPARITY_SCALE:-1.0}"
DISPARITY_OFFSET="${DISPARITY_OFFSET:-0.0}"
UNCERTAINTY_TH="${UNCERTAINTY_TH:--0.09}"
STEREO_NODE_NAME="${STEREO_NODE_NAME:-StereoNetNode}"

echo "Launching hobot_stereonet_new"
echo "  workspace: ${WS_DIR}"
echo "  model: ${STEREONET_MODEL_FILE_PATH}"
echo "  calib: ${STEREO_CALIB_FILE_PATH}"
echo "  local_image: ${USE_LOCAL_IMAGE}"
echo "  stereo_image_topic: ${STEREO_IMAGE_TOPIC}"

exec ros2 launch hobot_stereonet_new stereonet_model.launch.py \
  stereo_image_topic:="${STEREO_IMAGE_TOPIC}" \
  stereo_combine_mode:="${STEREO_COMBINE_MODE}" \
  use_combined_stereo_topic:="${USE_COMBINED_STEREO_TOPIC}" \
  use_separate_image_topics:="${USE_SEPARATE_IMAGE_TOPICS}" \
  use_compressed_image_topics:="${USE_COMPRESSED_IMAGE_TOPICS}" \
  wait_for_camera_info:="${WAIT_FOR_CAMERA_INFO}" \
  left_image_topic:="${LEFT_IMAGE_TOPIC}" \
  right_image_topic:="${RIGHT_IMAGE_TOPIC}" \
  left_compressed_image_topic:="${LEFT_COMPRESSED_IMAGE_TOPIC}" \
  right_compressed_image_topic:="${RIGHT_COMPRESSED_IMAGE_TOPIC}" \
  left_camera_info_topic:="${LEFT_CAMERA_INFO_TOPIC}" \
  right_camera_info_topic:="${RIGHT_CAMERA_INFO_TOPIC}" \
  camera_info_topic:="${CAMERA_INFO_TOPIC}" \
  stereo_pair_time_tolerance_sec:="${STEREO_PAIR_TIME_TOLERANCE_SEC}" \
  need_rectify:="${NEED_RECTIFY}" \
  rectify_bgr:="${RECTIFY_BGR}" \
  use_local_image:="${USE_LOCAL_IMAGE}" \
  local_image_path:="${LOCAL_IMAGE_PATH}" \
  stereo_calib_file_path:="${STEREO_CALIB_FILE_PATH}" \
  stereonet_model_file_path:="${STEREONET_MODEL_FILE_PATH}" \
  camera_fx:="${CAMERA_FX}" \
  camera_fy:="${CAMERA_FY}" \
  camera_cx:="${CAMERA_CX}" \
  camera_cy:="${CAMERA_CY}" \
  camera_info_width:="${CAMERA_INFO_WIDTH}" \
  camera_info_height:="${CAMERA_INFO_HEIGHT}" \
  base_line:="${BASE_LINE}" \
  postprocess:="${POSTPROCESS}" \
  max_disp:="${MAX_DISP}" \
  min_valid_depth_m:="${MIN_VALID_DEPTH_M}" \
  max_valid_depth_m:="${MAX_VALID_DEPTH_M}" \
  depth_median_filter_size:="${DEPTH_MEDIAN_FILTER_SIZE}" \
  depth_scale:="${DEPTH_SCALE}" \
  depth_offset_mm:="${DEPTH_OFFSET_MM}" \
  disparity_scale:="${DISPARITY_SCALE}" \
  disparity_offset:="${DISPARITY_OFFSET}" \
  uncertainty_th:="${UNCERTAINTY_TH}" \
  stereo_node_name:="${STEREO_NODE_NAME}" \
  log_level:="${LOG_LEVEL}" \
  "$@"
