#!/usr/bin/env python3
import argparse
import math
import threading
from itertools import islice

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage, Image, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


DEFAULT_CAMERA_BAG_PATH = (
    "/home/youfeng/debug/06/11/bag/"
    "rosbag_E38B4FB3945D_camera_202602061139"
)

DEFAULT_CAMERA_BAG_IMAGE_TOPICS = [
    "/camera_sensors/rotation/sc132gs/left/image_rect/compressed",
    "/camera_sensors/rotation/sc132gs/right/image_rect/compressed",
]

LEFT_CAMERA_IMAGE_TOPIC = DEFAULT_CAMERA_BAG_IMAGE_TOPICS[0]
RIGHT_CAMERA_IMAGE_TOPIC = DEFAULT_CAMERA_BAG_IMAGE_TOPICS[1]
STEREO_PAIR_WINDOW = "camera_sensors_rotation_sc132gs_stereo_image_rect"

DEFAULT_IMAGE_TOPICS = [
    *DEFAULT_CAMERA_BAG_IMAGE_TOPICS,
    "/StereoNetNode/stereonet_visual",
    "/StereoNetNode/stereonet_depth",
]

DEFAULT_CLOUD_TOPICS = [
    "/StereoNetNode/stereonet_pointcloud2",
    "/perception_node/stereo/pcl_output",
]

DEPTH_TOPIC = "/StereoNetNode/stereonet_depth"
VISUAL_TOPIC = "/StereoNetNode/stereonet_visual"

DEFAULT_LOCAL_VISUAL_SOURCE_TOPICS = [
    LEFT_CAMERA_IMAGE_TOPIC,
]

LOCAL_VISUAL_WINDOW = "StereoNetNode_stereonet_visual_local"
MIN_VISUAL_DEPTH_METERS = 0.35
MAX_VISUAL_DEPTH_METERS = 6.0
MIN_VALID_DEPTH_METERS = MIN_VISUAL_DEPTH_METERS
MAX_VALID_DEPTH_METERS = MAX_VISUAL_DEPTH_METERS
INVALID_DEPTH_MM = 65535
DEPTH_CLICK_RADIUS = 2


def _clean_window_name(topic):
    return topic.strip("/").replace("/", "_") or "root"


def _looks_like_compressed_image_topic(topic):
    return topic.endswith("/compressed") or topic.endswith("/compressedDepth")


def _stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _image_to_numpy(msg):
    encoding = msg.encoding.lower()

    if encoding == "nv12":
        width = msg.width
        height = msg.height
        yuv = np.frombuffer(msg.data, dtype=np.uint8)
        expected = height * 3 // 2 * width
        if yuv.size < expected:
            raise ValueError(
                f"NV12 data too small: {yuv.size} bytes, expected at least {expected}"
            )
        yuv = yuv[:expected].reshape((height * 3 // 2, width))
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV12)

    table = {
        "mono8": (np.uint8, 1),
        "8uc1": (np.uint8, 1),
        "mono16": (np.uint16, 1),
        "16uc1": (np.uint16, 1),
        "32fc1": (np.float32, 1),
        "64fc1": (np.float64, 1),
        "bgr8": (np.uint8, 3),
        "rgb8": (np.uint8, 3),
        "bgra8": (np.uint8, 4),
        "rgba8": (np.uint8, 4),
        "8uc3": (np.uint8, 3),
        "8uc4": (np.uint8, 4),
    }
    if encoding not in table:
        raise ValueError(f"unsupported image encoding: {msg.encoding}")

    dtype, channels = table[encoding]
    item_size = np.dtype(dtype).itemsize
    row_items = msg.step // item_size
    expected_items = row_items * msg.height
    raw = np.frombuffer(msg.data, dtype=dtype, count=expected_items)

    if channels == 1:
        image = raw.reshape((msg.height, row_items))[:, : msg.width]
        return image.copy()

    row_pixels = row_items // channels
    image = raw.reshape((msg.height, row_pixels, channels))[:, : msg.width, :]
    if encoding in ("rgb8", "rgba8"):
        code = cv2.COLOR_RGB2BGR if channels == 3 else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(image, code)
    if channels == 4:
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return image.copy()


def _compressed_image_to_numpy(msg):
    data = np.frombuffer(msg.data, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f"failed to decode compressed image: {msg.format}")
    if image.ndim == 2:
        return image.copy()
    if image.shape[2] == 4:
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return image.copy()


def _depth_to_display(depth):
    finite = np.isfinite(depth)
    valid = finite & (depth > 0)
    if not np.any(valid):
        return np.zeros((*depth.shape[:2], 3), dtype=np.uint8)

    values = depth[valid].astype(np.float32)
    lo = float(np.percentile(values, 1.0))
    hi = float(np.percentile(values, 99.0))
    if hi <= lo:
        hi = lo + 1.0

    normalized = np.zeros(depth.shape[:2], dtype=np.uint8)
    scaled = np.clip((depth.astype(np.float32) - lo) * 255.0 / (hi - lo), 0, 255)
    normalized[valid] = scaled[valid].astype(np.uint8)
    color = cv2.applyColorMap(normalized, cv2.COLORMAP_JET)
    color[~valid] = (0, 0, 0)
    return color


def _depth_to_meters_and_mask(depth):
    if depth is None or depth.size == 0:
        return None, None

    if np.issubdtype(depth.dtype, np.integer):
        meters = depth.astype(np.float32) / 1000.0
        valid = (depth > 0) & (depth != INVALID_DEPTH_MM)
    else:
        meters = depth.astype(np.float32)
        valid = np.isfinite(meters) & (meters > 0)
    valid &= (meters >= MIN_VALID_DEPTH_METERS) & (meters <= MAX_VALID_DEPTH_METERS)
    return meters, valid


def _reference_depth_to_display(depth, output_size):
    width, height = output_size
    if width <= 0 or height <= 0:
        return np.zeros((1, 1, 3), dtype=np.uint8)

    if depth is None:
        return np.zeros((height, width, 3), dtype=np.uint8)

    if depth.shape[1] != width or depth.shape[0] != height:
        depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)

    meters, valid = _depth_to_meters_and_mask(depth)
    normalized = np.zeros((height, width), dtype=np.uint8)
    if meters is not None and valid is not None and np.any(valid):
        clamped = np.clip(meters, MIN_VISUAL_DEPTH_METERS, MAX_VISUAL_DEPTH_METERS)
        inverse = (MAX_VISUAL_DEPTH_METERS - clamped) / (
            MAX_VISUAL_DEPTH_METERS - MIN_VISUAL_DEPTH_METERS
        )
        normalized[valid] = np.round(inverse[valid] * 255.0).astype(np.uint8)

    color = cv2.applyColorMap(normalized, cv2.COLORMAP_JET)
    if valid is not None:
        color[~valid] = (0, 0, 0)
    return color


def _fallback_depth_for_y(y, rows):
    safe_rows = max(1, rows)
    clamped_y = min(max(int(y), 0), safe_rows - 1)
    t = (float(clamped_y) + 0.5) / float(safe_rows)
    return MAX_VISUAL_DEPTH_METERS - t * (
        MAX_VISUAL_DEPTH_METERS - MIN_VISUAL_DEPTH_METERS
    )


def _median_depth_in_roi_meters(depth, x0, y0, x1, y1):
    fallback_rows = max(1, y1)
    if depth is None or depth.size == 0:
        return _fallback_depth_for_y((y0 + y1) // 2, fallback_rows)

    h, w = depth.shape[:2]
    x0 = min(max(x0, 0), w)
    x1 = min(max(x1, x0 + 1), w)
    y0 = min(max(y0, 0), h)
    y1 = min(max(y1, y0 + 1), h)
    roi = depth[y0:y1, x0:x1]
    meters, valid = _depth_to_meters_and_mask(roi)
    if meters is None or valid is None or not np.any(valid):
        return _fallback_depth_for_y((y0 + y1) // 2, max(fallback_rows, h))
    return float(np.median(meters[valid]))


def _fit_label_font_scale(label, cell_size, thickness):
    max_scale = 0.8
    min_scale = 0.35
    text_size, baseline = cv2.getTextSize(
        label, cv2.FONT_HERSHEY_SIMPLEX, 1.0, thickness
    )
    if text_size[0] <= 0 or text_size[1] <= 0:
        return min_scale
    width_scale = max(1, cell_size[0] - 10) / float(text_size[0])
    height_scale = max(1, cell_size[1] // 2 - 8) / float(text_size[1] + baseline)
    return min(max(min(width_scale, height_scale, max_scale), min_scale), max_scale)


def _draw_depth_grid(image, depth):
    if image is None or image.size == 0:
        return image

    if depth is not None and (
        depth.shape[1] != image.shape[1] or depth.shape[0] != image.shape[0]
    ):
        label_depth = cv2.resize(
            depth, (image.shape[1], image.shape[0]), interpolation=cv2.INTER_NEAREST
        )
    else:
        label_depth = depth

    grid_cols = 6
    grid_rows = 5
    grid_color = (235, 235, 235)
    thickness = max(1, min(image.shape[1], image.shape[0]) // 260)

    for col in range(1, grid_cols):
        x = image.shape[1] * col // grid_cols
        cv2.line(image, (x, 0), (x, image.shape[0] - 1), grid_color, thickness)
    for row in range(1, grid_rows):
        y = image.shape[0] * row // grid_rows
        cv2.line(image, (0, y), (image.shape[1] - 1, y), grid_color, thickness)

    for row in range(grid_rows):
        for col in range(1, grid_cols):
            x0 = image.shape[1] * col // grid_cols
            x1 = image.shape[1] * (col + 1) // grid_cols
            y0 = image.shape[0] * row // grid_rows
            y1 = image.shape[0] * (row + 1) // grid_rows
            distance = _median_depth_in_roi_meters(label_depth, x0, y0, x1, y1)
            label = f"{distance:.2f}m"
            cell_size = (max(1, x1 - x0), max(1, y1 - y0))
            font_scale = _fit_label_font_scale(label, cell_size, thickness + 1)
            text_size, _baseline = cv2.getTextSize(
                label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thickness + 1
            )
            origin = (
                x0 + max(3, (cell_size[0] - text_size[0]) // 2),
                y0 + max(text_size[1] + 2, (cell_size[1] + text_size[1]) // 2),
            )
            cv2.putText(
                image,
                label,
                (origin[0] + 1, origin[1] + 1),
                cv2.FONT_HERSHEY_SIMPLEX,
                font_scale,
                (40, 40, 40),
                thickness + 2,
                cv2.LINE_AA,
            )
            cv2.putText(
                image,
                label,
                origin,
                cv2.FONT_HERSHEY_SIMPLEX,
                font_scale,
                (255, 255, 255),
                thickness + 1,
                cv2.LINE_AA,
            )
    return image


def _compose_vertical_visual(bgr_image, depth):
    if bgr_image is None or bgr_image.size == 0 or depth is None or depth.size == 0:
        return None

    if bgr_image.ndim == 2:
        top = cv2.cvtColor(bgr_image, cv2.COLOR_GRAY2BGR)
    else:
        top = bgr_image.copy()

    cell_size = (depth.shape[1], depth.shape[0])
    if top.shape[1] != cell_size[0] or top.shape[0] != cell_size[1]:
        top = cv2.resize(top, cell_size, interpolation=cv2.INTER_AREA)

    bottom = _reference_depth_to_display(depth, cell_size)
    _draw_depth_grid(top, depth)
    _draw_depth_grid(bottom, depth)
    return cv2.vconcat([top, bottom])


def _format_depth_value(value, dtype):
    if not np.isfinite(value):
        return "depth: invalid"
    if np.issubdtype(dtype, np.integer):
        return f"depth: {int(value)} mm ({float(value) / 1000.0:.3f} m)"
    return f"depth: {float(value):.3f} m"


def _format_depth_sample(depth, x, y, radius=DEPTH_CLICK_RADIUS):
    if depth is None or depth.size == 0:
        return "depth: invalid"

    h, w = depth.shape[:2]
    x0 = max(0, int(x) - radius)
    x1 = min(w, int(x) + radius + 1)
    y0 = max(0, int(y) - radius)
    y1 = min(h, int(y) + radius + 1)
    roi = depth[y0:y1, x0:x1]
    meters, valid = _depth_to_meters_and_mask(roi)
    if meters is None or valid is None or not np.any(valid):
        return "depth: invalid"

    median_meters = float(np.median(meters[valid]))
    if np.issubdtype(depth.dtype, np.integer):
        median_mm = int(round(median_meters * 1000.0))
        return f"depth: {median_mm} mm ({median_meters:.3f} m, med5)"
    return f"depth: {median_meters:.3f} m (med5)"


def _scale_to_fit(image, max_width, max_height):
    height, width = image.shape[:2]
    scale = min(1.0, max_width / max(width, 1), max_height / max(height, 1))
    if scale >= 0.999:
        return image, 1.0
    resized = cv2.resize(
        image,
        (max(1, int(width * scale)), max(1, int(height * scale))),
        interpolation=cv2.INTER_AREA,
    )
    return resized, scale


def _draw_text_with_outline(image, text, origin, scale=0.55, color=(255, 255, 255)):
    cv2.putText(
        image,
        text,
        origin,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        (0, 0, 0),
        3,
        cv2.LINE_AA,
    )
    cv2.putText(
        image,
        text,
        origin,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        1,
        cv2.LINE_AA,
    )


def _compose_stereo_pair(left_state, right_state):
    left = left_state["image"]
    right = right_state["image"]
    if left.ndim == 2:
        left = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
    else:
        left = left.copy()
    if right.ndim == 2:
        right = cv2.cvtColor(right, cv2.COLOR_GRAY2BGR)
    else:
        right = right.copy()

    target_h = min(left.shape[0], right.shape[0])
    if left.shape[0] != target_h:
        left_w = max(1, int(round(left.shape[1] * target_h / left.shape[0])))
        left = cv2.resize(left, (left_w, target_h), interpolation=cv2.INTER_AREA)
    if right.shape[0] != target_h:
        right_w = max(1, int(round(right.shape[1] * target_h / right.shape[0])))
        right = cv2.resize(right, (right_w, target_h), interpolation=cv2.INTER_AREA)

    composite = cv2.hconcat([left, right])
    divider_x = left.shape[1]
    cv2.line(composite, (divider_x, 0), (divider_x, target_h - 1), (45, 45, 45), 2)
    _draw_text_with_outline(
        composite,
        f"L {LEFT_CAMERA_IMAGE_TOPIC}  {left_state['encoding']}  t={left_state['stamp']:.3f}",
        (8, 24),
        0.52,
    )
    _draw_text_with_outline(
        composite,
        f"R {RIGHT_CAMERA_IMAGE_TOPIC}  {right_state['encoding']}  t={right_state['stamp']:.3f}",
        (divider_x + 8, 24),
        0.52,
    )
    return composite


def _field_names(msg):
    return {field.name for field in msg.fields}


def _empty_cloud_canvas(message):
    canvas = np.full((720, 960, 3), 18, dtype=np.uint8)
    cv2.putText(
        canvas,
        message,
        (24, 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (220, 220, 220),
        2,
        cv2.LINE_AA,
    )
    return canvas


def _cloud_msg_to_points(msg, max_points, forward_field, lateral_field, height_field):
    names = _field_names(msg)
    required = [forward_field, lateral_field, height_field]
    missing = [name for name in required if name not in names]
    if missing:
        raise ValueError(f"missing PointCloud2 fields: {', '.join(missing)}")

    field_names = tuple(required)
    raw_points = pc2.read_points(msg, field_names=field_names, skip_nans=True)

    if isinstance(raw_points, np.ndarray):
        raw_points = raw_points.reshape(-1)[:max_points]
        if raw_points.dtype.names:
            points = np.column_stack([raw_points[name] for name in field_names]).astype(
                np.float32, copy=False
            )
        else:
            points = np.asarray(raw_points, dtype=np.float32).reshape(
                (-1, len(field_names))
            )
    else:
        rows = list(islice(raw_points, max_points))
        if rows and hasattr(rows[0], "dtype") and rows[0].dtype.names:
            points = np.asarray(
                [[row[name] for name in field_names] for row in rows], dtype=np.float32
            )
        else:
            points = np.asarray(rows, dtype=np.float32).reshape((-1, len(field_names)))

    if points.size == 0:
        return points.reshape((0, len(field_names)))

    finite = np.all(np.isfinite(points), axis=1)
    return points[finite]


def _default_cloud_view():
    return {
        "yaw": math.radians(-32.0),
        "pitch": math.radians(-24.0),
        "zoom": 1.9,
        "dragging": False,
        "last_xy": None,
    }


def _rotation_matrix(yaw, pitch):
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    yaw_matrix = np.array(
        [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float32
    )
    pitch_matrix = np.array(
        [[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]], dtype=np.float32
    )
    return pitch_matrix @ yaw_matrix


def _project_world_points(world, center, span, view, canvas_shape):
    rotation = _rotation_matrix(view["yaw"], view["pitch"])
    rotated = (world - center) @ rotation.T
    zoom = max(float(view.get("zoom", 1.0)), 0.1)
    focal = min(canvas_shape[0], canvas_shape[1]) * 1.5
    camera_distance = max(span * 2.55 / zoom, span * 0.28)
    denom = np.maximum(camera_distance - rotated[:, 2], span * 0.08)
    u = canvas_shape[1] * 0.5 + rotated[:, 0] * focal / denom
    v = canvas_shape[0] * 0.54 - rotated[:, 1] * focal / denom
    return u, v, rotated[:, 2]


def _draw_projected_line(canvas, start, end, center, span, view, color, thickness=1):
    points = np.asarray([start, end], dtype=np.float32)
    u, v, _depth = _project_world_points(points, center, span, view, canvas.shape[:2])
    p0 = (int(round(u[0])), int(round(v[0])))
    p1 = (int(round(u[1])), int(round(v[1])))
    cv2.line(canvas, p0, p1, color, thickness, cv2.LINE_AA)


def _draw_spatial_reference(canvas, bounds, center, span, view):
    l_min, l_max, h_min, h_max, f_min, f_max = bounds
    grid_color = (58, 58, 58)
    edge_color = (88, 88, 88)

    for lateral in np.linspace(l_min, l_max, 6):
        _draw_projected_line(
            canvas,
            (lateral, h_min, f_min),
            (lateral, h_min, f_max),
            center,
            span,
            view,
            grid_color,
        )
    for forward in np.linspace(f_min, f_max, 6):
        _draw_projected_line(
            canvas,
            (l_min, h_min, forward),
            (l_max, h_min, forward),
            center,
            span,
            view,
            grid_color,
        )

    corners = [
        (l_min, h_min, f_min),
        (l_max, h_min, f_min),
        (l_max, h_min, f_max),
        (l_min, h_min, f_max),
        (l_min, h_max, f_min),
        (l_max, h_max, f_min),
        (l_max, h_max, f_max),
        (l_min, h_max, f_max),
    ]
    edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ]
    for start_idx, end_idx in edges:
        _draw_projected_line(
            canvas,
            corners[start_idx],
            corners[end_idx],
            center,
            span,
            view,
            edge_color,
        )


def _cloud_to_spatial(points, view, forward_field, lateral_field, height_field):
    canvas = np.full((720, 960, 3), 18, dtype=np.uint8)
    if points.size == 0:
        return _empty_cloud_canvas("no valid points"), 0, 0

    forward = points[:, 0]
    lateral = points[:, 1]
    height = points[:, 2]

    f_min, f_max = np.percentile(forward, [0.5, 99.5])
    l_min, l_max = np.percentile(lateral, [0.5, 99.5])
    h_min, h_max = np.percentile(height, [0.5, 99.5])
    if f_max <= f_min:
        f_max = f_min + 1.0
    if l_max <= l_min:
        l_max = l_min + 1.0
    if h_max <= h_min:
        h_max = h_min + 1.0

    f_pad = (f_max - f_min) * 0.08
    l_pad = (l_max - l_min) * 0.08
    h_pad = (h_max - h_min) * 0.12
    f_min -= f_pad
    f_max += f_pad
    l_min -= l_pad
    l_max += l_pad
    h_min -= h_pad
    h_max += h_pad

    world = np.column_stack((lateral, height, forward)).astype(np.float32, copy=False)
    center = np.asarray(
        [(l_min + l_max) * 0.5, (h_min + h_max) * 0.5, (f_min + f_max) * 0.5],
        dtype=np.float32,
    )
    span = float(max(l_max - l_min, h_max - h_min, f_max - f_min, 1e-3))
    bounds = (l_min, l_max, h_min, h_max, f_min, f_max)
    _draw_spatial_reference(canvas, bounds, center, span, view)

    u, v, view_depth = _project_world_points(world, center, span, view, canvas.shape[:2])
    u = np.round(u).astype(np.int32)
    v = np.round(v).astype(np.int32)
    margin = 4
    inside = (
        (u >= margin)
        & (u < canvas.shape[1] - margin)
        & (v >= margin)
        & (v < canvas.shape[0] - margin)
    )
    if not np.any(inside):
        return _empty_cloud_canvas(f"{len(points)} valid points, none in view"), len(points), 0

    u = u[inside]
    v = v[inside]
    height = height[inside]
    view_depth = view_depth[inside]
    color_idx = np.clip((height - h_min) * 255.0 / (h_max - h_min), 0, 255).astype(
        np.uint8
    )
    colors = cv2.applyColorMap(
        color_idx.reshape((-1, 1)), cv2.COLORMAP_TURBO
    ).reshape((-1, 3))

    order = np.argsort(view_depth)
    u = u[order]
    v = v[order]
    colors = colors[order]
    for du, dv in ((0, 0), (1, 0), (0, 1)):
        canvas[v + dv, u + du] = colors

    cv2.putText(
        canvas,
        f"points {len(points)} / shown {len(u)}  spatial view",
        (24, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.62,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        (
            f"{forward_field}: {f_min:.2f}..{f_max:.2f}  "
            f"{lateral_field}: {l_min:.2f}..{l_max:.2f}  "
            f"{height_field}: {h_min:.2f}..{h_max:.2f}"
        ),
        (24, canvas.shape[0] - 12),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (210, 210, 210),
        1,
        cv2.LINE_AA,
    )
    return canvas, len(points), len(u)


class StereoNetLiveViewer(Node):
    def __init__(self, args):
        super().__init__("stereonet_live_viewer")
        self._args = args
        self._lock = threading.Lock()
        self._images = {}
        self._clouds = {}
        self._depth_raw = None
        self._depth_click = None
        self._depth_scale = 1.0
        self._vertical_depth_views = {}
        self._cloud_views = {}
        self._warned = set()
        self._windows = set()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self._subs = []
        for topic in args.image_topic:
            if _looks_like_compressed_image_topic(topic):
                self._subs.append(
                    self.create_subscription(
                        CompressedImage,
                        topic,
                        self._make_compressed_image_cb(topic),
                        qos,
                    )
                )
            else:
                self._subs.append(
                    self.create_subscription(
                        Image,
                        topic,
                        self._make_image_cb(topic),
                        qos,
                    )
                )
        for topic in args.cloud_topic:
            self._subs.append(self.create_subscription(PointCloud2, topic, self._make_cloud_cb(topic), qos))

        self._timer = self.create_timer(1.0 / max(args.fps, 1.0), self._draw)
        self.get_logger().info("Subscribed image topics: " + ", ".join(args.image_topic))
        self.get_logger().info("Subscribed pointcloud topics: " + ", ".join(args.cloud_topic))
        self.get_logger().info("Default camera bag: " + DEFAULT_CAMERA_BAG_PATH)

    def _warn_once(self, key, message):
        if key in self._warned:
            return
        self._warned.add(key)
        self.get_logger().warn(message)

    def _make_image_cb(self, topic):
        def callback(msg):
            try:
                image = _image_to_numpy(msg)
            except Exception as exc:
                self._warn_once(("image", topic), f"failed to convert {topic}: {exc}")
                return

            with self._lock:
                if topic == DEPTH_TOPIC:
                    self._depth_raw = image
                self._images[topic] = {
                    "image": image,
                    "encoding": msg.encoding,
                    "stamp": _stamp_to_sec(msg.header.stamp),
                    "shape": image.shape,
                }

        return callback

    def _make_compressed_image_cb(self, topic):
        def callback(msg):
            try:
                image = _compressed_image_to_numpy(msg)
            except Exception as exc:
                self._warn_once(("compressed_image", topic), f"failed to convert {topic}: {exc}")
                return

            with self._lock:
                self._images[topic] = {
                    "image": image,
                    "encoding": "compressed" if not msg.format else f"compressed:{msg.format}",
                    "stamp": _stamp_to_sec(msg.header.stamp),
                    "shape": image.shape,
                }

        return callback

    def _make_cloud_cb(self, topic):
        def callback(msg):
            try:
                points = _cloud_msg_to_points(
                    msg,
                    self._args.max_cloud_points,
                    self._args.forward_field,
                    self._args.lateral_field,
                    self._args.height_field,
                )
            except Exception as exc:
                self._warn_once(("cloud", topic), f"failed to render {topic}: {exc}")
                return

            with self._lock:
                self._clouds[topic] = {
                    "stamp": _stamp_to_sec(msg.header.stamp),
                    "points": points,
                    "count": len(points),
                    "frame_id": msg.header.frame_id,
                }

        return callback

    def _get_cloud_view_locked(self, window):
        view = self._cloud_views.get(window)
        if view is None:
            view = _default_cloud_view()
            self._cloud_views[window] = view
        return view

    def _ensure_window(self, name, mouse_callback=None, mouse_param=None):
        if name in self._windows:
            return
        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE)
        if mouse_callback is not None:
            cv2.setMouseCallback(name, mouse_callback, mouse_param)
        self._windows.add(name)

    def _on_cloud_mouse(self, event, x, y, flags, param):
        window = param if isinstance(param, str) else ""
        if not window:
            return

        with self._lock:
            view = self._get_cloud_view_locked(window)
            if event == cv2.EVENT_LBUTTONDOWN:
                view["dragging"] = True
                view["last_xy"] = (x, y)
            elif event == cv2.EVENT_LBUTTONUP:
                view["dragging"] = False
                view["last_xy"] = None
            elif event == cv2.EVENT_MOUSEMOVE and view.get("dragging"):
                last_xy = view.get("last_xy")
                if last_xy is None:
                    view["last_xy"] = (x, y)
                    return
                dx = x - last_xy[0]
                dy = y - last_xy[1]
                view["yaw"] += dx * 0.008
                pitch = view["pitch"] + dy * 0.006
                view["pitch"] = min(
                    max(pitch, math.radians(-82.0)), math.radians(82.0)
                )
                view["last_xy"] = (x, y)
            elif event == cv2.EVENT_MOUSEWHEEL:
                zoom = float(view.get("zoom", 1.0))
                zoom *= 1.12 if flags > 0 else 1.0 / 1.12
                view["zoom"] = min(max(zoom, 0.35), 5.0)

    def _set_depth_click(self, raw_x, raw_y, source):
        with self._lock:
            depth = self._depth_raw
        if depth is None:
            return

        raw_x = min(max(int(raw_x), 0), depth.shape[1] - 1)
        raw_y = min(max(int(raw_y), 0), depth.shape[0] - 1)
        text = _format_depth_sample(depth, raw_x, raw_y)

        with self._lock:
            self._depth_click = (raw_x, raw_y, text)
        self.get_logger().info(f"{source} depth click ({raw_x}, {raw_y}) {text}")

    def _on_depth_mouse(self, event, x, y, _flags, _param):
        if event not in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
            return
        if event == cv2.EVENT_MOUSEMOVE and self._depth_click is None:
            return

        with self._lock:
            depth = self._depth_raw
            scale = self._depth_scale
        if depth is None:
            return

        raw_x = int(round(x / max(scale, 1e-6)))
        raw_y = int(round(y / max(scale, 1e-6)))
        self._set_depth_click(raw_x, raw_y, "depth")

    def _on_vertical_visual_mouse(self, event, x, y, _flags, param):
        if event not in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
            return
        if event == cv2.EVENT_MOUSEMOVE and self._depth_click is None:
            return

        window = param if isinstance(param, str) else LOCAL_VISUAL_WINDOW
        with self._lock:
            view = self._vertical_depth_views.get(window)
        if not view:
            return

        scale = max(float(view.get("scale", 1.0)), 1e-6)
        panel_height = int(view.get("panel_height", 0))
        raw_x = int(round(x / scale))
        raw_y = int(round(y / scale))
        if panel_height > 0 and raw_y >= panel_height:
            raw_y -= panel_height
        self._set_depth_click(raw_x, raw_y, "visual")

    def _draw_depth_overlay(self, display, raw_shape, scale):
        click = self._depth_click
        if click is None:
            return display

        raw_x, raw_y, text = click
        x = int(raw_x * scale)
        y = int(raw_y * scale)
        cv2.line(display, (x, 0), (x, display.shape[0] - 1), (255, 255, 255), 1)
        cv2.line(display, (0, y), (display.shape[1] - 1, y), (255, 255, 255), 1)

        label = f"({raw_x}, {raw_y}) {text}"
        tx = min(max(x + 8, 6), max(6, display.shape[1] - 360))
        ty = min(max(y - 10, 24), display.shape[0] - 12)
        cv2.putText(display, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
        return display

    def _draw_vertical_depth_overlay(self, display, panel_height, scale):
        click = self._depth_click
        if click is None or panel_height <= 0:
            return display

        raw_x, raw_y, text = click
        x = int(raw_x * scale)
        y_top = int(raw_y * scale)
        y_bottom = int((raw_y + panel_height) * scale)
        cv2.line(display, (x, 0), (x, display.shape[0] - 1), (255, 255, 255), 1)
        for y in (y_top, y_bottom):
            if 0 <= y < display.shape[0]:
                cv2.line(display, (0, y), (display.shape[1] - 1, y), (255, 255, 255), 1)

        label = f"({raw_x}, {raw_y}) {text}"
        tx = min(max(x + 8, 6), max(6, display.shape[1] - 360))
        ty = min(max(y_bottom - 10, 24), display.shape[0] - 12)
        cv2.putText(display, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
        return display

    def _select_local_visual_source(self, images):
        for topic in DEFAULT_LOCAL_VISUAL_SOURCE_TOPICS:
            state = images.get(topic)
            if state is not None:
                return topic, state

        for topic, state in images.items():
            if topic in (DEPTH_TOPIC, VISUAL_TOPIC):
                continue
            image = state.get("image")
            if image is not None and image.ndim in (2, 3):
                return topic, state
        return None, None

    def _draw(self):
        with self._lock:
            images = dict(self._images)
            clouds = dict(self._clouds)
            depth = None if self._depth_raw is None else self._depth_raw.copy()

        left_state = images.get(LEFT_CAMERA_IMAGE_TOPIC)
        right_state = images.get(RIGHT_CAMERA_IMAGE_TOPIC)
        if left_state is not None and right_state is not None:
            window = STEREO_PAIR_WINDOW
            self._ensure_window(window)
            display = _compose_stereo_pair(left_state, right_state)
            display, _scale = _scale_to_fit(
                display,
                self._args.max_stereo_width,
                self._args.max_image_height,
            )
            cv2.imshow(window, display)

        for topic, state in images.items():
            if topic in (LEFT_CAMERA_IMAGE_TOPIC, RIGHT_CAMERA_IMAGE_TOPIC):
                continue

            window = _clean_window_name(topic)
            is_depth = topic == DEPTH_TOPIC
            is_vertical_visual = topic == VISUAL_TOPIC
            mouse_cb = None
            if is_depth:
                mouse_cb = self._on_depth_mouse
            elif is_vertical_visual and depth is not None:
                mouse_cb = self._on_vertical_visual_mouse
            self._ensure_window(window, mouse_cb, window)

            image = state["image"]
            if is_depth:
                display = _depth_to_display(image)
            elif image.ndim == 2:
                display = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            else:
                display = image.copy()

            header = f"{topic}  {state['encoding']}  {state['shape']}  t={state['stamp']:.3f}"
            cv2.putText(display, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(display, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)

            display, scale = _scale_to_fit(display, self._args.max_image_width, self._args.max_image_height)
            if is_depth:
                with self._lock:
                    self._depth_scale = scale
                display = self._draw_depth_overlay(display, image.shape, scale)
            elif is_vertical_visual:
                panel_height = max(1, image.shape[0] // 2)
                with self._lock:
                    self._vertical_depth_views[window] = {
                        "scale": scale,
                        "panel_height": panel_height,
                    }
                display = self._draw_vertical_depth_overlay(display, panel_height, scale)
            cv2.imshow(window, display)

        if depth is not None and VISUAL_TOPIC not in images:
            source_topic, source_state = self._select_local_visual_source(images)
            if source_state is not None:
                composite = _compose_vertical_visual(source_state["image"], depth)
                if composite is not None:
                    window = LOCAL_VISUAL_WINDOW
                    self._ensure_window(window, self._on_vertical_visual_mouse, window)
                    header = f"{source_topic} + {DEPTH_TOPIC}  {composite.shape}"
                    cv2.putText(composite, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(composite, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
                    display, scale = _scale_to_fit(
                        composite,
                        self._args.max_image_width,
                        self._args.max_image_height,
                    )
                    panel_height = depth.shape[0]
                    with self._lock:
                        self._vertical_depth_views[window] = {
                            "scale": scale,
                            "panel_height": panel_height,
                        }
                    display = self._draw_vertical_depth_overlay(display, panel_height, scale)
                    cv2.imshow(window, display)

        for topic, state in clouds.items():
            window = _clean_window_name(topic)
            self._ensure_window(window, self._on_cloud_mouse, window)
            with self._lock:
                view = dict(self._get_cloud_view_locked(window))
            display, _count, _shown = _cloud_to_spatial(
                state["points"],
                view,
                self._args.forward_field,
                self._args.lateral_field,
                self._args.height_field,
            )
            header = f"{topic}  frame={state['frame_id']}  t={state['stamp']:.3f}"
            cv2.putText(display, header, (24, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(display, header, (24, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (235, 235, 235), 1, cv2.LINE_AA)
            cv2.imshow(window, display)

        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            self.get_logger().info("Exit requested from OpenCV window")
            rclpy.shutdown()


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Subscribe StereoNet output or camera-bag topics, show images/clouds, "
            "inspect depth by clicking the depth image, and compose a vertical "
            "left/depth view when depth is available."
        )
    )
    parser.add_argument("--image-topic", action="append", default=None, help="Image topic to display. Can be used multiple times.")
    parser.add_argument("--cloud-topic", action="append", default=None, help="PointCloud2 topic to display. Can be used multiple times.")
    parser.add_argument("--fps", type=float, default=30.0, help="OpenCV refresh rate.")
    parser.add_argument("--max-image-width", type=int, default=960, help="Maximum displayed image width.")
    parser.add_argument("--max-image-height", type=int, default=960, help="Maximum displayed image height.")
    parser.add_argument("--max-stereo-width", type=int, default=1280, help="Maximum displayed stereo-pair width.")
    parser.add_argument("--max-cloud-points", type=int, default=60000, help="Maximum points sampled from each cloud frame.")
    parser.add_argument("--forward-field", default="x", help="PointCloud2 field used as forward/depth axis.")
    parser.add_argument("--lateral-field", default="y", help="PointCloud2 field used as lateral axis.")
    parser.add_argument("--height-field", default="z", help="PointCloud2 field used for height/color.")
    args = parser.parse_args(remove_ros_args()[1:])
    if args.image_topic is None:
        args.image_topic = list(DEFAULT_IMAGE_TOPICS)
    if args.cloud_topic is None:
        args.cloud_topic = list(DEFAULT_CLOUD_TOPICS)
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = StereoNetLiveViewer(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
