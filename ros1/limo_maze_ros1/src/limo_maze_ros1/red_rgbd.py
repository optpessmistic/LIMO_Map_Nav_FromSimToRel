"""Red RGB-D surrogate on a rectified, registered color image plane (Melodic)."""
from __future__ import division

import cv2
import numpy as np


def image_array(msg):
    """Read the wire layout, including padded rows and non-native byte order."""
    formats = {"rgb8": ("uint8", 3), "bgr8": ("uint8", 3),
               "16UC1": ("uint16", 1), "32FC1": ("float32", 1)}
    if msg.encoding not in formats:
        raise ValueError("Unsupported image encoding: " + msg.encoding)
    name, channels = formats[msg.encoding]
    dtype = np.dtype(name).newbyteorder(">" if msg.is_bigendian else "<")
    height, width, step = msg.height, msg.width, msg.step
    pixel_size = dtype.itemsize * channels
    if min(height, width) <= 0 or step < width * pixel_size or len(msg.data) != step * height:
        raise ValueError("Image dimensions, step and data length disagree")
    if channels == 1:
        shape, strides = (height, width), (step, pixel_size)
    else:
        shape, strides = (height, width, channels), (step, pixel_size, dtype.itemsize)
    return np.ndarray(shape, dtype=dtype, buffer=msg.data, strides=strides)


def camera_model(rgb, depth, info, sync_slop=0.05, info_age=2.0):
    """Return fx, fy, cx, cy for a registered monocular RGB-D pair."""
    stamps = [msg.header.stamp.to_nsec() for msg in (rgb, depth, info)]
    if min(stamps) <= 0 or abs(stamps[0] - stamps[1]) > sync_slop * 1e9:
        raise ValueError("RGB/depth stamps are missing or exceed synchronization tolerance")
    if abs(stamps[0] - stamps[2]) > info_age * 1e9:
        raise ValueError("CameraInfo timestamp is outside the calibration window")
    frame = rgb.header.frame_id
    if not frame or frame != depth.header.frame_id or frame != info.header.frame_id:
        raise ValueError("Registered depth and RGB calibration must share the RGB optical frame")
    if any((msg.width, msg.height) != (rgb.width, rgb.height) for msg in (depth, info)):
        raise ValueError("Registered depth and calibration must match the RGB dimensions")
    if (info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset or
            info.roi.width not in (0, rgb.width) or info.roi.height not in (0, rgb.height)):
        raise ValueError("Use full-resolution unbinned RGB calibration")
    p = np.asarray(info.P, dtype=float)
    if (info.K[0] <= 0 or not np.isfinite(info.K[0]) or not np.isfinite(p).all() or
            p[0] <= 0 or p[5] <= 0 or not 0 <= p[2] < rgb.width or not 0 <= p[6] < rgb.height or
            not np.allclose(p[[1, 3, 4, 7, 8, 9, 10, 11]], [0, 0, 0, 0, 0, 0, 1, 0]) or
            not np.allclose(np.reshape(info.R, (3, 3)), np.eye(3), atol=1e-5)):
        raise ValueError("Expected calibrated monocular rectified RGB projection")
    return p[0], p[5], p[2], p[6]


def red_points(rgb, depth, info, min_area=30):
    fx, fy, cx, cy = camera_model(rgb, depth, info)
    if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding not in ("16UC1", "32FC1"):
        raise ValueError("Expected RGB8/BGR8 plus 16UC1 millimeters or 32FC1 meters")
    color = image_array(rgb)
    depth_m = image_array(depth).astype(np.float32, copy=False)
    if depth.encoding == "16UC1":
        depth_m *= 0.001
    with np.errstate(invalid="ignore"):
        valid = np.isfinite(depth_m) & (depth_m >= 0.15) & (depth_m <= 6.0)
    if not valid.any():
        raise ValueError("Frame has no usable depth between 0.15 and 6 meters")

    code = cv2.COLOR_RGB2HSV if rgb.encoding == "rgb8" else cv2.COLOR_BGR2HSV
    hsv = cv2.cvtColor(color, code)
    mask = cv2.inRange(hsv, (0, 141, 77), (7, 255, 255))
    mask |= cv2.inRange(hsv, (173, 141, 77), (179, 255, 255))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    points = []
    for label in range(1, count):
        x, y, width, height, area = stats[label]
        if area < min_area:
            continue
        # Discard the outer fifth on each edge, where color and depth may bleed.
        left, right = x + width // 5, x + width - width // 5
        top, bottom = y + height // 5, y + height - height // 5
        rows, cols = np.where(labels[top:bottom, left:right] == label)
        rows, cols = rows + top, cols + left
        good = valid[rows, cols]
        if good.sum() < 8 or good.sum() * 2 < rows.size:
            continue
        rows, cols = rows[good], cols[good]
        samples = depth_m[rows, cols]
        median = np.median(samples)
        deviations = np.abs(samples - median)
        mad = np.median(deviations)
        if mad > max(0.02, 0.1 * median):
            continue
        keep = deviations <= max(0.05, 3 * 1.4826 * mad)
        if keep.sum() < 8:
            continue
        u, v, z = np.median(cols[keep]), np.median(rows[keep]), np.median(samples[keep])
        points.append((float((u - cx) * z / fx), float((v - cy) * z / fy), float(z)))
    return points
