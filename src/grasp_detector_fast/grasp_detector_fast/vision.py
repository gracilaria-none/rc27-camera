"""Per-frame RGB-D measurements. No ROS, camera or GUI required."""

from dataclasses import dataclass, fields
from math import isfinite

from _grasp_vision import measure
import numpy as np


@dataclass(frozen=True)
class VisionConfig:
    # Fractional image coordinates of the inspection rectangle.
    roi_x: float = 0.2
    roi_y: float = 0.2
    roi_width: float = 0.6
    roi_height: float = 0.6
    red_h_low_max: int = 10
    red_h_high_min: int = 170
    blue_h_min: int = 95
    blue_h_max: int = 135
    min_saturation: int = 90
    min_value: int = 50
    color_coverage: float = 0.85
    mixed_min_share: float = 0.20
    component_fraction: float = 0.75
    min_centroid_separation: float = 0.18
    near_min_m: float = 0.10
    near_max_m: float = 0.22
    far_min_m: float = 0.30
    min_valid_ratio: float = 0.65
    min_depth_support: float = 0.75
    min_joint_ratio: float = 0.50

    def __post_init__(self):
        for field in fields(self):
            v = getattr(self, field.name)
            if not isfinite(v):
                raise ValueError(f'{field.name} must be finite')
        for origin, size in [(self.roi_x, self.roi_width), (self.roi_y, self.roi_height)]:
            if origin < 0 or size <= 0 or origin + size > 1:
                raise ValueError('ROI must fit in the image')
        if not (0 <= self.red_h_low_max < self.blue_h_min < self.blue_h_max
                < self.red_h_high_min <= 179):
            raise ValueError('HSV hue intervals must be ordered and disjoint')
        if not (0 < self.min_saturation <= 255 and 0 < self.min_value <= 255):
            raise ValueError('S and V minima must be in [1,255]')
        if not 0 < self.near_min_m < self.near_max_m < self.far_min_m:
            raise ValueError('Expected 0 < near_min_m < near_max_m < far_min_m')
        for v in (self.color_coverage, self.mixed_min_share, self.component_fraction,
                  self.min_valid_ratio, self.min_depth_support, self.min_joint_ratio,
                  self.min_centroid_separation):
            if not 0 < v <= 1:
                raise ValueError('Ratio thresholds must be in (0,1]')
        if not (0.5 < self.color_coverage and self.mixed_min_share <= 0.5
                and self.mixed_min_share > 1 - self.color_coverage):
            raise ValueError('Choose non-overlapping pure and mixed color thresholds')


@dataclass(frozen=True)
class Observation:
    color: str
    distance_m: float
    red_ratio: float
    blue_ratio: float
    valid_ratio: float
    joint_ratio: float
    evidence: str
    reason: str
    roi: tuple[int, int, int, int]


def observe(bgr, depth, cfg=VisionConfig()):
    """Inputs are registered uint8 BGR and uint16 millimetres or float32 metres."""
    if bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8:
        raise ValueError('Expected uint8 BGR image')
    if depth.shape != bgr.shape[:2]:
        raise ValueError('Depth must be registered to color at the same resolution')
    h, w = depth.shape
    x, y = round(w * cfg.roi_x), round(h * cfg.roi_y)
    x2 = round(w * (cfg.roi_x + cfg.roi_width))
    y2 = round(h * (cfg.roi_y + cfg.roi_height))
    if min(x2 - x, y2 - y) < 8:
        raise ValueError('ROI must be at least 8 x 8 pixels')
    if depth.dtype not in (np.uint16, np.float32):
        raise ValueError('Expected uint16 millimetres or float32 metres')
    rgb, z = bgr[y:y2, x:x2], depth[y:y2, x:x2]
    if rgb.strides[1:] != (3, 1) or rgb.strides[0] < rgb.shape[1]*3:
        rgb = np.ascontiguousarray(rgb)
    if (z.strides[1] != z.itemsize or z.strides[0] < z.shape[1]*z.itemsize
            or not z.flags.aligned):
        z = z.copy(order='C')
    hsv = (cfg.red_h_low_max, cfg.red_h_high_min, cfg.blue_h_min, cfg.blue_h_max,
           cfg.min_saturation, cfg.min_value)
    color, red, blue, count, near, far, overlap, distance = measure(
        rgb, z, hsv, cfg.color_coverage, cfg.mixed_min_share, cfg.component_fraction,
        cfg.min_centroid_separation, cfg.near_min_m, cfg.near_max_m, cfg.far_min_m,
        cfg.min_valid_ratio)
    valid_ratio, joint = count / z.size, overlap / z.size
    if valid_ratio < cfg.min_valid_ratio:
        evidence, reason = 'UNKNOWN', 'invalid_depth'
        distance = float('nan')
    elif far / count >= cfg.min_depth_support:
        evidence, reason = 'FAR', 'far'
    elif near / count < cfg.min_depth_support:
        evidence, reason = 'UNKNOWN', 'ambiguous_depth'
    elif color == 'UNKNOWN':
        evidence, reason = 'UNKNOWN', 'ambiguous_color'
    elif joint < cfg.min_joint_ratio:
        evidence, reason = 'UNKNOWN', 'insufficient_overlap'
    else:
        evidence, reason = 'NEAR', 'near_and_color'
    return Observation(color, distance, red, blue,
                       valid_ratio, joint, evidence, reason, (x, y, x2, y2))
