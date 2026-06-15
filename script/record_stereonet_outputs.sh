#!/usr/bin/env bash

set -uo pipefail

duration_sec="${1:-20}"
output_dir="${2:-/userdata/hobot_stereonet_test/bags}"
bag_prefix="${3:-stereonet_outputs}"

source_setup() {
  local setup_file="$1"
  local had_nounset=0

  [[ $- == *u* ]] && had_nounset=1
  set +u
  # shellcheck disable=SC1090
  source "${setup_file}"
  [[ ${had_nounset} -eq 1 ]] && set -u
}

source_overlay() {
  local install_dir="$1"

  if [[ -f "${install_dir}/local_setup.bash" ]]; then
    source_setup "${install_dir}/local_setup.bash"
  elif [[ -f "${install_dir}/setup.bash" ]]; then
    source_setup "${install_dir}/setup.bash"
  fi
}

record_pid=""
record_process_group=0
stop_reason=""
stopping=0

is_record_running() {
  [[ -n "${record_pid}" ]] && kill -0 "${record_pid}" 2>/dev/null
}

signal_recording() {
  local signal_name="$1"

  if [[ ${record_process_group} -eq 1 ]]; then
    kill "-${signal_name}" "-${record_pid}" 2>/dev/null || true
  else
    kill "-${signal_name}" "${record_pid}" 2>/dev/null || true
  fi
}

stop_recording() {
  local reason="$1"

  [[ -z "${stop_reason}" ]] && stop_reason="${reason}"
  if [[ ${stopping} -eq 1 ]]; then
    return 0
  fi
  stopping=1

  if ! is_record_running; then
    return 0
  fi

  echo "Stopping ros2 bag record (${reason})..."
  signal_recording INT

  for _ in 1 2 3 4 5; do
    is_record_running || return 0
    sleep 1
  done

  echo "ros2 bag record did not stop after SIGINT; sending SIGTERM..."
  signal_recording TERM

  for _ in 1 2 3; do
    is_record_running || return 0
    sleep 1
  done

  if is_record_running; then
    echo "ros2 bag record did not stop after SIGTERM; sending SIGKILL..."
    signal_recording KILL
  fi
}

handle_interrupt() {
  stop_recording "interrupt"
}

cleanup() {
  local exit_code="$?"

  if [[ -n "${record_pid}" ]] && is_record_running; then
    stop_recording "exit"
    if is_record_running; then
      echo "Recorder still running during cleanup." >&2
    fi
  fi

  trap - INT TERM EXIT
  return "${exit_code}"
}

summarize_bag() {
  local bag_path="$1"
  local data_file=""

  if [[ ! -d "${bag_path}" ]]; then
    echo "Bag directory was not created: ${bag_path}" >&2
    return 1
  fi

  echo "Bag path: ${bag_path}"
  du -sh "${bag_path}" || true

  if [[ -s "${bag_path}/metadata.yaml" ]]; then
    echo "Bag metadata: present"
  else
    echo "Bag metadata: missing or empty" >&2
  fi

  data_file="$(find "${bag_path}" -maxdepth 1 -type f \( -name '*.db3' -o -name '*.mcap' \) -size +0c -print -quit 2>/dev/null || true)"
  if [[ -n "${data_file}" ]]; then
    echo "Bag data file: ${data_file}"
  else
    echo "Bag data file: missing or empty" >&2
  fi

  timeout -k 2s 10s ros2 bag info "${bag_path}" || true
}

if ! [[ "${duration_sec}" =~ ^[1-9][0-9]*$ ]]; then
  echo "Usage: $0 [duration_seconds] [output_dir] [bag_prefix]" >&2
  echo "duration_seconds must be a positive integer." >&2
  exit 2
fi

trap handle_interrupt INT TERM
trap cleanup EXIT

if [[ -f /opt/ros/humble/setup.bash ]]; then
  source_setup /opt/ros/humble/setup.bash
fi

source_overlay /app/BestMow/install
source_overlay /userdata/hobot_stereonet_test/install

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" &&
      -f /opt/ros/fastdds.xml ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/ros/fastdds.xml
fi

topics=(
  /perception_node/stereo/pcl_output
  /StereoNetNode/rectified_image
  /StereoNetNode/rectified_right_image
  /StereoNetNode/stereonet_depth
  /StereoNetNode/stereonet_pointcloud2
  /StereoNetNode/stereonet_visual
)

mkdir -p "${output_dir}"
bag_path="${output_dir%/}/${bag_prefix}_$(date +%Y%m%d_%H%M%S)"

echo "Recording ${#topics[@]} topics for ${duration_sec}s"
echo "Bag path: ${bag_path}"
printf '  %s\n' "${topics[@]}"

topic_list="$(timeout -k 1s 2s ros2 topic list 2>/dev/null || true)"
if [[ -n "${topic_list}" ]]; then
  echo "Topic availability:"
  for topic in "${topics[@]}"; do
    if grep -Fxq "${topic}" <<<"${topic_list}"; then
      echo "  [present] ${topic}"
    else
      echo "  [missing] ${topic}"
    fi
  done
else
  echo "Topic list unavailable within 2s; continuing recording anyway."
fi

if command -v setsid >/dev/null 2>&1; then
  setsid ros2 bag record -o "${bag_path}" "${topics[@]}" &
  record_process_group=1
else
  ros2 bag record -o "${bag_path}" "${topics[@]}" &
fi
record_pid=$!

start_epoch="$(date +%s)"
while is_record_running; do
  now_epoch="$(date +%s)"
  if (( now_epoch - start_epoch >= duration_sec )); then
    stop_recording "duration reached"
    break
  fi
  sleep 1 || true
done

wait "${record_pid}"
record_rc=$?
trap - INT TERM EXIT

if [[ ${record_rc} -eq 0 || ${record_rc} -eq 130 || ${record_rc} -eq 143 ||
      -n "${stop_reason}" ]]; then
  echo "Recording stopped (${stop_reason:-ros2 exited})."
  summarize_bag "${bag_path}" || true
  exit 0
fi

echo "ros2 bag record failed, exit code: ${record_rc}" >&2
summarize_bag "${bag_path}" || true
exit "${record_rc}"
