"""Exercise both depth encodings through dense, non-contiguous and flat ROIs."""
from dataclasses import asdict

import numpy as np
import pytest

from grasp_detector_fast.vision import observe, VisionConfig


@pytest.mark.parametrize('dtype', [np.uint16, np.float32])
def test_dense_layout_and_even_median(dtype):
    rng = np.random.default_rng(120)
    image = rng.integers(0, 255, (96, 128, 3), dtype=np.uint8)
    z = rng.integers(100, 220, (96, 128), dtype=np.uint16)
    if dtype == np.float32:
        z = z.astype(dtype) / 1000
        z[::7] = np.nan
    else:
        z[::7] = 65535
    image, z = image[::-1, ::2], z[::-1, ::2]
    result = observe(image, z)
    assert asdict(result) == asdict(observe(image.copy(), z.copy()))
    x, y, right, bottom = result.roi
    values = z[y:bottom, x:right]
    if dtype == np.uint16:
        values = values[values != 65535].astype(np.float32) / 1000
    assert result.distance_m == np.nanmedian(values)


def test_small_islands_are_removed_before_component_check():
    cfg = VisionConfig(roi_x=0., roi_y=0., roi_width=1., roi_height=1.)
    image = np.zeros((100, 120, 3), np.uint8)
    image[:, :, 2] = 255
    image[:, 59:61] = 0
    z = np.full(image.shape[:2], 150, dtype=np.uint16)
    assert observe(image, z, cfg).color == 'UNKNOWN'
    image[:, 59:61, 2] = 255
    z[-1, -1] = 65535
    result = observe(image, z, cfg)
    assert result.color == 'RED'
    assert result.joint_ratio == (z.size-1)/z.size


@pytest.mark.parametrize('dtype', [np.uint16, np.float32])
def test_dense_high_cardinality_depth(dtype):
    rng = np.random.default_rng(442)
    image = np.full((100, 130, 3), (200, 0, 0), np.uint8)
    depth = rng.integers(1, 65535, image.shape[:2], dtype=np.uint16)
    if dtype == np.float32:
        depth = rng.random(depth.shape, dtype=np.float32)
    cfg = VisionConfig(roi_x=0., roi_y=0., roi_width=1., roi_height=1.)
    expected = depth.astype(np.float32) / 1000 if dtype == np.uint16 else depth
    assert observe(image, depth, cfg).distance_m == np.median(expected)
