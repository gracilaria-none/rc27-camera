"""Seeded differential checks using both installed Humble versions."""
from dataclasses import asdict
import json

import numpy as np

from grasp_detector.vision import observe, VisionConfig
from grasp_detector_fast.vision import observe as observe_fast
from rgbd_cube_and_tower_arm.benchmark import Camera, render, scene, Detector
from rgbd_cube_and_tower_arm_fast.detector import Detector as FastDetector


def grasp(rng):
    for i in range(600):
        h, w = rng.integers(25, 175, size=2)
        bgr = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
        if i % 4:
            split = w // (i % 4)
            bgr[:, :split] = (255, 0, 0)
            bgr[:, split:] = (0, 0, 255)
            bgr[rng.random((h, w)) < .03] = 0
        z = rng.choice([0, 100, 220, 99, 221, 300, 160, 170, 65535],
                       size=(h, w)).astype(np.uint16)
        if i % 3 == 1:
            z = z.astype(np.float32) / 1000
            z[z > 5] = np.nan
        if i % 3 == 2:
            z = rng.random((h, w), dtype=np.float32)
            z[::10] = np.inf
        if i % 2:
            z, bgr = z[:, ::-1], bgr[:, ::-1]
        cfg = (VisionConfig(roi_x=0., roi_y=0., roi_width=1., roi_height=1.)
               if i % 5 == 0 else VisionConfig())
        a, b = observe(bgr, z, cfg), observe_fast(bgr, z, cfg)
        assert json.dumps(asdict(a), default=float) == json.dumps(asdict(b), default=float), (i, a, b)
    print('PASS grasp: 600 random images', flush=True)


def arm(rng):
    for i in range(64):
        w, h = map(int, rng.integers([200, 165], [610, 440]))
        cam = Camera().scaled(w, h)
        target = ['blue-tower', 'mixed', 'red', 'red-blue'][i % 4]
        rgb, z = render(scene(target), i/10, cam, noise_mm=i % 5, holes=.01*(i % 6), seed=i)
        if i % 7 == 0:
            z[::7] = np.nan
        if i % 11 == 0:
            z[:] = 0.
        config = dict(depth_morph_kernel=i % 6, support_stride=3+i % 4)
        engines = [cls(config) for cls in (Detector, FastDetector)]
        a, b = [d.geometry.segment(z, cam.roi()) for d in engines]
        assert (a[0], a[2:5], a[7]) == (b[0], b[2:5], b[7]), i
        np.testing.assert_array_equal(a[5], b[5])
        np.testing.assert_array_equal(a[6], b[6])
        old, new = [[asdict(o) for o in d.detect(rgb, z, cam)] for d in engines]
        assert old == new, i
    print('PASS arm: 64 varied resolutions and kernels', flush=True)


if __name__ == '__main__':
    random = np.random.default_rng(2755)
    grasp(random)
    arm(random)
