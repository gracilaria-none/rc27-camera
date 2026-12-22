"""Per-frame RGB-D measurements. No ROS, camera or GUI required."""

from dataclasses import dataclass, fields
from math import isfinite

import cv2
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


def _blob(mask):
    """Return support of the largest solid component and its normalized centroid."""
    binary = mask.astype(np.uint8)
    clean = cv2.morphologyEx(binary, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, centers = cv2.connectedComponentsWithStats(clean, connectivity=8)
    if n < 2:
        return 0.0, None
    j = 1 + stats[1:, cv2.CC_STAT_AREA].argmax()
    return stats[j, cv2.CC_STAT_AREA] / mask.sum(), centers[j] / mask.shape[::-1]


def _classify_color(red, blue, cfg):
    r, b = float(red.mean()), float(blue.mean())
    if r >= cfg.color_coverage and _blob(red)[0] >= cfg.component_fraction:
        return 'RED'
    if b >= cfg.color_coverage and _blob(blue)[0] >= cfg.component_fraction:
        return 'BLUE'
    if min(r, b) >= cfg.mixed_min_share and r + b >= cfg.color_coverage:
        rf, rc = _blob(red)
        bf, bc = _blob(blue)
        if (min(rf, bf) >= cfg.component_fraction
                and np.linalg.norm(rc - bc) >= cfg.min_centroid_separation):
            return 'RED_BLUE'
    return 'UNKNOWN'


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
    hue, sat, val = cv2.split(cv2.cvtColor(bgr[y:y2, x:x2], cv2.COLOR_BGR2HSV))
    chromatic = (sat >= cfg.min_saturation) & (val >= cfg.min_value)
    red = chromatic & ((hue <= cfg.red_h_low_max) | (hue >= cfg.red_h_high_min))
    blue = chromatic & (hue >= cfg.blue_h_min) & (hue <= cfg.blue_h_max)
    color = _classify_color(red, blue, cfg)

    z = depth[y:y2, x:x2]
    if z.dtype == np.uint16:
        valid = (z > 0) & (z != 65535)
        meters = z.astype(np.float32) / 1000.0
    elif z.dtype == np.float32:
        valid = np.isfinite(z) & (z > 0)
        meters = z
    else:
        raise ValueError('Expected uint16 millimetres or float32 metres')
    count = int(valid.sum())
    valid_ratio = count / z.size
    distance = float(np.median(meters[valid])) if count else float('nan')
    near = valid & (meters >= cfg.near_min_m) & (meters <= cfg.near_max_m)
    far = valid & (meters >= cfg.far_min_m)
    target = red if color == 'RED' else blue if color == 'BLUE' else red | blue
    joint = float((target & near).mean())
    if valid_ratio < cfg.min_valid_ratio:
        evidence, reason = 'UNKNOWN', 'invalid_depth'
        distance = float('nan')
    elif far.sum() / count >= cfg.min_depth_support:
        evidence, reason = 'FAR', 'far'
    elif near.sum() / count < cfg.min_depth_support:
        evidence, reason = 'UNKNOWN', 'ambiguous_depth'
    elif color == 'UNKNOWN':
        evidence, reason = 'UNKNOWN', 'ambiguous_color'
    elif joint < cfg.min_joint_ratio:
        evidence, reason = 'UNKNOWN', 'insufficient_overlap'
    else:
        evidence, reason = 'NEAR', 'near_and_color'
    return Observation(color, distance, float(red.mean()), float(blue.mean()),
                       valid_ratio, joint, evidence, reason, (x, y, x2, y2))
