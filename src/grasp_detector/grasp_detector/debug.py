"""Debug output is separate from sensor values used by the classifier."""

import ctypes
import math
import os

import cv2
import numpy as np


def window_available():
    # Qt on Linux can abort (rather than raise) when no X server is reachable.
    if not os.environ.get('DISPLAY'):
        return False
    try:
        xlib = ctypes.CDLL('libX11.so.6')
        xlib.XOpenDisplay.restype = ctypes.c_void_p
        display = xlib.XOpenDisplay(None)
        if display:
            xlib.XCloseDisplay(ctypes.c_void_p(display))
            return True
    except OSError:
        pass
    return False


def draw_debug(bgr, obs, decision):
    """Show the inspection ROI and measurements without painting over the source."""
    width, height = 640, 480
    if bgr is None:
        frame = np.full((height, width, 3), 40, np.uint8)
        lines = [decision.status, decision.reason]
    else:
        frame = bgr.copy()
        x, y, x2, y2 = obs.roi
        cv2.rectangle(frame, (x, y), (x2 - 1, y2 - 1), (245, 245, 245), 2)
        distance = f'{obs.distance_m:.3f} m' if math.isfinite(obs.distance_m) else 'N/A'
        lines = [
            f'{decision.status}   {obs.color}   {decision.reason}',
            f'Depth {distance}   valid {obs.valid_ratio:.0%}   joint {obs.joint_ratio:.0%}',
            f'Red {obs.red_ratio:.1%}   Blue {obs.blue_ratio:.1%}',
        ]
    scale = min(0.59, frame.shape[1] / 570, frame.shape[0] / 240)
    step = max(1, int(scale * 40))
    cv2.rectangle(frame, (0, 0), (frame.shape[1], step * len(lines) + 6), (24, 24, 24), -1)
    accent = {'GRASPED': (125, 238, 127), 'NOT_GRASPED': (175, 190, 255),
              'DROPPED': (96, 96, 255)}.get(decision.status, (32, 210, 255))
    for i, line in enumerate(lines):
        cv2.putText(frame, line, (8, step * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, accent if i == 0 else (230, 230, 230), 1, cv2.LINE_AA)
    return frame
