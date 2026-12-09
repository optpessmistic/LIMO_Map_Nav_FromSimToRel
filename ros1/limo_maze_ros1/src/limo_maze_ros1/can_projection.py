"""Project raw depth samples into a separate RGB camera (metres)."""
from __future__ import division
import cv2
import numpy as np


def calibration(info, image):
    if (info.width, info.height) != (image.width, image.height):
        raise ValueError("CameraInfo and image dimensions differ")
    if info.header.frame_id and info.header.frame_id != image.header.frame_id:
        raise ValueError("CameraInfo optical frame mismatch")
    if (info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset
            or info.roi.width not in (0, image.width) or info.roi.height not in (0, image.height)):
        raise ValueError("Cropped or binned camera model unsupported")
    k = np.asarray(info.K, np.float64).reshape(3, 3)
    d = np.asarray(info.D, np.float64)
    if (info.distortion_model not in ("plumb_bob", "rational_polynomial", "")
            or len(d) not in (0, 4, 5, 8) or not np.isfinite(d).all()
            or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1])):
        raise ValueError("Unsupported or uncalibrated camera")
    return k, d if len(d) else None


def depth_rays(shape, model):
    step = 2
    rows, cols = np.mgrid[0:shape[0]:step, 0:shape[1]:step]
    pixels = np.stack((cols, rows), axis=-1).astype(np.float32).reshape(-1, 1, 2)
    xy = cv2.undistortPoints(pixels, model[0], model[1]).reshape(-1, 2)
    return np.column_stack((xy, np.ones(len(xy), np.float32)))


def register_depth(depth_m, rays, rotation, translation, color_model, shape):
    z = depth_m[::2, ::2].reshape(-1)
    with np.errstate(invalid="ignore"):
        valid = np.isfinite(z) & (z >= .15) & (z <= 6)
    xyz = (rays[valid] * z[valid, None]).dot(rotation.T) + translation
    xyz = xyz[np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > .01)]
    if not len(xyz):
        raise ValueError("No usable depth")
    uv = cv2.projectPoints(xyz.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                           color_model[0], color_model[1])[0].reshape(-1, 2)
    h, w = shape
    keep = ((uv[:, 0] >= 0) & (uv[:, 0] < w-.5) & (uv[:, 1] >= 0) & (uv[:, 1] < h-.5))
    pix = np.rint(uv[keep]).astype(np.int32)
    xyz = xyz[keep]
    # For collisions in the RGB image, keep the nearest visible surface.
    ids = pix[:, 1] * w + pix[:, 0]
    order = np.lexsort((xyz[:, 2], ids))
    select = order[np.r_[True, np.diff(ids[order]) != 0]] if len(order) else order
    return pix[select], xyz[select]


def can_surface(box, bgr, pixels, xyz):
    x, y, r, b = np.asarray(box, dtype=float)
    h, w = bgr.shape[:2]
    if not (0 <= x < r <= w and 0 <= y < b <= h):
        return None
    dx, dy = (r-x)*.15, (b-y)*.15
    u, v = pixels.T
    inside = (u >= x+dx) & (u < r-dx) & (v >= y+dy) & (v < b-dy)
    left, top, right, bottom = int(x+dx), int(y+dy), int(np.ceil(r-dx)), int(np.ceil(b-dy))
    hsv = cv2.cvtColor(bgr[top:bottom,left:right], cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    red = ((hue <= 12) | (hue >= 168)) & (sat >= 75) & (val >= 35)
    if not inside.any():
        return None
    points = xyz[inside][red[v[inside]-top, u[inside]-left]]
    if len(points) < max(12, red.sum()*.06, red.size*.018):
        return None
    z = points[:, 2]
    median = np.median(z)
    if np.percentile(z, 75) - np.percentile(z, 25) > max(.04, .05*median):
        return None
    core = points[np.abs(z-median) <= max(.025, .025*median)]
    return np.median(core, axis=0) if len(core) >= 12 else None
