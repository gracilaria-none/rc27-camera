from dataclasses import replace

import cv2
import numpy as np
import pytest

from grasp_detector_fast.vision import VisionConfig, observe

FULL = VisionConfig(roi_x=0.0, roi_y=0.0, roi_width=1.0, roi_height=1.0)
RED = (0, 0, 240)
BLUE = (220, 0, 0)


def pair(color=RED, mm=150):
    return np.full((80, 120, 3), color, np.uint8), np.full((80, 120), mm, np.uint16)


@pytest.mark.parametrize('hue,expected', [(0, 'RED'), (179, 'RED'), (115, 'BLUE'),
                                          (70, 'UNKNOWN'), (25, 'UNKNOWN')])
def test_hsv(hue, expected):
    hsv, depth = pair((hue, 230, 200))
    obs = observe(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), depth)
    assert obs.color == expected


@pytest.mark.parametrize('color', [(235, 235, 235), (0, 0, 23), (0, 0, 0)])
def test_achromatic_and_dark(color):
    assert observe(*pair(color)).evidence == 'UNKNOWN'


@pytest.mark.parametrize('orientation', ['top', 'left', 'diagonal', 'offset'])
def test_mixed(orientation):
    bgr, depth = pair()
    y, x = np.indices(depth.shape)
    mask = {'top': y < 40, 'left': x < 60, 'diagonal': x + y < 100, 'offset': x < 25}
    bgr[mask[orientation]] = BLUE
    obs = observe(bgr, depth, FULL)
    assert obs.color == 'RED_BLUE' and obs.evidence == 'NEAR'
    assert obs.red_ratio + obs.blue_ratio == pytest.approx(1)


def test_mixed_is_not_speckle():
    bgr, z = pair()
    bgr[np.indices(z.shape).sum(axis=0) % 2 == 0] = BLUE
    assert observe(bgr, z, FULL).color == 'UNKNOWN'


def test_coverage_boundary():
    bgr, z = pair()
    bgr[:, :18] = (100, 100, 100)
    assert observe(bgr, z, FULL).color == 'RED'
    bgr[:, 18] = (100, 100, 100)
    assert observe(bgr, z, FULL).color == 'UNKNOWN'


def test_roi_excludes_mount():
    bgr, z = pair(BLUE)
    bgr[:16] = RED
    z[:16] = 0
    obs = observe(bgr, z)
    assert obs.valid_ratio == obs.blue_ratio == 1
    assert obs.red_ratio == 0


@pytest.mark.parametrize('mm,expected', [(0, 'UNKNOWN'), (99, 'UNKNOWN'), (100, 'NEAR'),
                                         (220, 'NEAR'), (221, 'UNKNOWN'), (299, 'UNKNOWN'),
                                         (300, 'FAR'), (1000, 'FAR'), (65535, 'UNKNOWN')])
def test_depth_ranges(mm, expected):
    assert observe(*pair(mm=mm)).evidence == expected


def test_depth_units_holes_and_outliers():
    bgr, z = pair()
    z[:, :20] = 0
    z[:, -10:] = 2500
    a = observe(bgr, z, FULL)
    z = z.astype(np.float32) * .001
    z[:, :10] = np.nan
    z[:, 10:20] = np.inf
    b = observe(bgr, z, FULL)
    for obs in (a, b):
        assert obs.distance_m == pytest.approx(.15)
        assert obs.evidence == 'NEAR'
    z[:, :75] = -1
    obs = observe(bgr, z, FULL)
    assert obs.evidence == 'UNKNOWN' and np.isnan(obs.distance_m)


def test_near_median_is_not_enough():
    bgr, z = pair()
    z[:, :50] = 560
    obs = observe(bgr, z, FULL)
    assert obs.distance_m == pytest.approx(.15)
    assert obs.evidence == 'UNKNOWN'


def test_color_and_near_pixels_must_overlap():
    bgr, z = pair()
    bgr[:, :18] = (50, 50, 50)
    z[:, 80:] = 0
    z[:, 62:80] = 450
    assert observe(bgr, z, FULL).reason == 'insufficient_overlap'


def test_errors_do_not_resize_unregistered_images():
    bgr, depth = pair()
    with pytest.raises(ValueError):
        observe(bgr, depth[:, :-1])
    with pytest.raises(ValueError):
        observe(bgr, depth.astype(np.uint8))


@pytest.mark.parametrize('override', [
    {'roi_width': 1.2}, {'roi_y': -1.0}, {'far_min_m': .1}, {'near_min_m': np.nan},
    {'min_saturation': 0}, {'red_h_low_max': 120}, {'mixed_min_share': .1},
    {'min_joint_ratio': 0},
])
def test_config(override):
    with pytest.raises(ValueError):
        replace(FULL, **override)
