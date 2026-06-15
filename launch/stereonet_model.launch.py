# Copyright (c) 2022，Horizon Robotics.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch_ros.actions import Node
import os
from launch.substitutions import LaunchConfiguration

def declare_configurable_parameters(parameters):
    return [DeclareLaunchArgument(param['name'], default_value=param['default_value'], description=param['description']) for param in parameters]

def set_configurable_parameters(parameters):
    return dict([(param['name'], LaunchConfiguration(param['name'])) for param in parameters])

def generate_launch_description():

    stereo_calib_file_path =  os.path.join(
        get_package_share_directory('hobot_stereonet_new'),
        'config',
        'stereo.yaml'
    )

    stereonet_model_file_path =  os.path.join(
        get_package_share_directory('hobot_stereonet_new'),
        'config',
        'x5baseplus_alldata_woIsaac.bin'
    )
    local_image_path =  os.path.join(
        get_package_share_directory('hobot_stereonet_new'),
        'config'
    )

    node_params = [
        {'name':'stereo_image_topic', 'default_value':'/image_combine_raw', 'description': 'stereo_image_topic'},
        {'name':'use_combined_stereo_topic', 'default_value':'False', 'description': 'use_combined_stereo_topic'},
        {'name':'use_separate_image_topics', 'default_value':'False', 'description': 'use_separate_image_topics'},
        {'name':'use_compressed_image_topics', 'default_value':'True', 'description': 'use_compressed_image_topics'},
        {'name':'wait_for_camera_info', 'default_value':'True', 'description': 'wait_for_camera_info'},
        {'name':'left_image_topic', 'default_value':'/camera_sensors/rotation/sc132gs/left/image_rect', 'description': 'left_image_topic'},
        {'name':'right_image_topic', 'default_value':'/camera_sensors/rotation/sc132gs/right/image_rect', 'description': 'right_image_topic'},
        {'name':'left_compressed_image_topic', 'default_value':'/camera_sensors/rotation/sc132gs/left/image_rect/compressed', 'description': 'left_compressed_image_topic'},
        {'name':'right_compressed_image_topic', 'default_value':'/camera_sensors/rotation/sc132gs/right/image_rect/compressed', 'description': 'right_compressed_image_topic'},
        {'name':'stereo_pair_time_tolerance_sec', 'default_value':'0.20', 'description': 'stereo_pair_time_tolerance_sec'},
        {'name':'camera_info_topic', 'default_value':'/camera_right_info', 'description': 'camera_info_topic'},
        {'name':'left_camera_info_topic', 'default_value':'/camera_sensors/rotation/sc132gs/left/camera_info', 'description': 'left_camera_info_topic'},
        {'name':'right_camera_info_topic', 'default_value':'/camera_sensors/rotation/sc132gs/right/camera_info', 'description': 'right_camera_info_topic'},
        {'name':'camera_cx', 'default_value':'659.710', 'description': 'rectified_camera_cx'},
        {'name':'camera_cy', 'default_value':'360.584', 'description': 'rectified_camera_cy'},
        {'name':'camera_fx', 'default_value':'527.1931', 'description': 'rectified_camera_fx'},
        {'name':'camera_fy', 'default_value':'527.1931', 'description': 'rectified_camera_fy'},
        {'name':'camera_info_width', 'default_value':'1280', 'description': 'calibration image width used by camera intrinsics'},
        {'name':'camera_info_height', 'default_value':'720', 'description': 'calibration image height used by camera intrinsics'},
        {'name':'disparity_scale', 'default_value':'1.0', 'description': 'scale applied to model disparity before depth conversion'},
        {'name':'disparity_offset', 'default_value':'0.0', 'description': 'offset applied to model disparity before depth conversion'},
        {'name':'depth_scale', 'default_value':'1.0', 'description': 'scale applied to computed depth in millimeters'},
        {'name':'depth_offset_mm', 'default_value':'0.0', 'description': 'offset applied to computed depth in millimeters'},
        {'name':'need_rectify', 'default_value':'False', 'description': 'whether need_rectify or not'},
        {'name':'need_pcl_filter', 'default_value':'False', 'description': 'whether need_pcl_filter or not'},
        {'name':'base_line', 'default_value':'0.119893', 'description': 'base_line of stereo'},
        {'name':'height_min', 'default_value':'0.03', 'description': 'height_min'},
        {'name':'height_max', 'default_value':'5.0', 'description': 'height_max'},
        {'name':'save_image', 'default_value':'False', 'description': 'save_image'},
        {'name':'save_image_all', 'default_value':'False', 'description': 'save_image_all'},
        {'name':'save_image_dir', 'default_value':'./stereonet_images', 'description': 'save_image_dir'},
        {'name':'save_freq', 'default_value':'1', 'description': 'save_freq'},
        {'name':'save_image_to_nv12', 'default_value':'False', 'description': 'save_image_to_nv12'},
        {'name':'postprocess', 'default_value':'v2', 'description': 'postprocess'},
        {'name':'use_local_image', 'default_value':'False', 'description': 'use_local_image'},
        {'name':'use_usb_camera', 'default_value':'False', 'description': 'use_usb_camera'},
        {'name':'stereo_combine_mode', 'default_value':'1', 'description': 'stereo_combine_mode'},
        {'name':'stereo_calib_file_path', 'default_value': stereo_calib_file_path, 'description': 'stereo_calib_file_path'},
        {'name':'stereonet_model_file_path', 'default_value': stereonet_model_file_path, 'description': 'stereonet_model_file_path'},
        {'name':'local_image_path', 'default_value': local_image_path, 'description': 'local_image_path'},
        {'name':'log_level', 'default_value':'info', 'description': 'log_level'},
        {'name':'leaf_size', 'default_value':'0.05', 'description': 'leaf_size'},
        {'name':'stdv', 'default_value':'0.01', 'description': 'stdv'},
        {'name':'KMean', 'default_value':'10', 'description': 'KMean'},
        {'name':'alpha', 'default_value':'2', 'description': 'visual_alpha'},
        {'name':'beta', 'default_value':'0', 'description': 'visual_beta'},
        {'name':'max_disp', 'default_value':'192', 'description': 'max_disp'},
        {'name':'rectify_bgr', 'default_value':'False', 'description': 'rectify_bgr'},
        {'name':'image_format', 'default_value':'png', 'description': 'image_format'},
        {'name':'image_sleep', 'default_value':'1', 'description': 'image_sleep'},
        {'name':'depth_compare', 'default_value':'False', 'description': 'depth_compare'},
        {'name':'compare_depth_topic', 'default_value':'/camera/depth/image_rect_raw/compressedDepth', 'description': 'compare_depth_topic'},
        {'name':'visual_topic', 'default_value':'/StereoNetNode/stereonet_visual', 'description': 'visual_topic'},
        {'name':'compare_image_topic', 'default_value':'/camera/infra1/image_rect_raw/compressed', 'description': 'compare_image_topic'},
        {'name':'depth_type', 'default_value':'point',
         'description': 'depth_type when publish visual image, if it is point the depth is point of grid corner,'
                        'if it is region the depth is the average value of the rectangle region'},
        {'name':'render_type', 'default_value':'0', 'description': 'render_type: 0-render disp, 1-render disp auto, 2-render depth auto'},
        {'name':'render_need_filter', 'default_value':'True', 'description': 'render_need_filter'},
        {'name':'render_max_depth', 'default_value':'10000', 'description': 'render_max_depth'},
        {'name':'stereo_node_name', 'default_value':'StereoNetNode', 'description': 'stereo_node_name'},
        {'name':'depth_need_filter', 'default_value':'False', 'description': 'depth_need_filter'},
        {'name':'min_valid_depth_m', 'default_value':'0.35', 'description': 'minimum reliable depth in meters; smaller depth is published as invalid'},
        {'name':'max_valid_depth_m', 'default_value':'6.0', 'description': 'maximum reliable depth in meters; larger depth is published as invalid'},
        {'name':'depth_median_filter_size', 'default_value':'3', 'description': 'odd median filter kernel for depth image; set 0 to disable'},
        {'name':'pc_max_depth', 'default_value':'6.0', 'description': 'pc_max_depth'},
        {'name':'uncertainty_th', 'default_value':'-0.09', 'description': 'uncertainty_th'},
    ]

    runtime_ld_library_path = ':'.join([
        os.environ.get('LD_LIBRARY_PATH', ''),
        '/usr/hobot/lib',
        '/usr/hobot/lib/sensor',
        '/app/lib',
        '/app/pub/lib',
        '/middleware/lib',
        '/middleware/pub/lib',
        '/system/lib',
        '/system/usr/lib',
    ])

    launch = declare_configurable_parameters(node_params)
    launch.append(Node(
        package='hobot_stereonet_new',
        executable='stereonet_model_node',
        name=LaunchConfiguration('stereo_node_name'),
        output='screen',
        parameters=[set_configurable_parameters(node_params)],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        additional_env={'LD_LIBRARY_PATH': runtime_ld_library_path},
    ))

    boost = ExecuteProcess(
        cmd=[[
            'echo 1 > /sys/devices/system/cpu/cpufreq/boost '
        ]],
        shell=True
    )
    launch.append(boost)

    return LaunchDescription(launch)
