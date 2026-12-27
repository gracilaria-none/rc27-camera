"""Evidence that an old map position was actually inspected in a new RGB-D frame."""
import json
import math

import numpy as np
from _field_core_v4 import Frustum, clear_patch


def depth_view(msg, scale=0.0):
    """Borrow the message buffer. The ndarray retains ownership while in use."""
    fmt = msg.encoding.lower()
    if fmt in ('16uc1', 'mono16'):
        primitive, default = 'u2', .001
    elif fmt in ('32fc1', '32fc'):
        primitive, default = 'f4', 1.
    else:
        raise ValueError('unsupported depth encoding')
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + primitive)
    factor = float(scale) or default
    if (not math.isfinite(factor) or factor <= 0 or min(msg.height, msg.width) < 1
            or msg.step < msg.width*dtype.itemsize or len(msg.data) < msg.height*msg.step):
        raise ValueError('invalid depth image')
    raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                     strides=(msg.step, dtype.itemsize))
    return Depth(raw, factor)


class Depth:
    __slots__ = ('raw', 'factor', 'shape', 'dtype')

    def __init__(self, raw, factor):
        self.raw, self.factor = raw, factor
        self.shape, self.dtype = raw.shape, raw.dtype

    def __getitem__(self, key):
        # The tracker only needs 49 values per missing target. Convert after
        # indexing so padding, endian handling and float32 rounding are identical.
        raw = self.raw[key]
        result = np.multiply(raw, self.factor, dtype=np.float32)
        if self.dtype.kind == 'u':
            result[raw == 65535] = np.nan
        return result


def depth_metres(msg, scale=0.0):
    """Compatibility helper for callers explicitly requesting a full image."""
    return depth_view(msg, scale)[:, :]


class GeometryCache:
    """One exact pose/calibration entry. Never reuse objects, depth or validity."""
    key = value = None

    def get(self, origin, rotation, params):
        key = (origin.tobytes(), rotation.tobytes(), params)
        if key != self.key:
            frustum = Frustum(origin, rotation, *params)
            self.value = (frustum, frustum.polygon())
            self.key = key
        return self.value


class View:
    """A negative observation needs a healthy, unobstructed, calibrated view.

    Rotation maps camera optical vectors (right/down/forward) into the map.
    The polygon is only for display. Clearing uses 3-D bounding volumes.
    """

    def __init__(self, origin, rotation, cfg, doc, depth=None, cache=None):
        self._valid = False
        self.cache = cache
        self.polygon = []
        self.depth = depth
        try:
            self._configure(origin, rotation, cfg, doc)
        except (KeyError, TypeError, AttributeError, ValueError, OverflowError):
            # A camera that omits optional metadata can still add observations,
            # but the absence of a detection in such a frame proves nothing.
            self._valid = False

    def _configure(self, origin, rotation, cfg, doc):
        intr = doc['intrinsics']
        image = doc.get('image', intr)
        w, h = int(image['width']), int(image['height'])
        if intr.get('width', w) != w or intr.get('height', h) != h:
            return
        fx, fy, cx, cy = (float(intr[key]) for key in ('fx', 'fy', 'cx', 'cy'))
        params = (w, h, fx, fy, cx, cy, float(cfg.get('view_margin_px', 12)),
            float(cfg.get('view_min_m', .30)),
            min(float(cfg.get('max_range', 4.)), float(cfg.get('view_max_m', 3.))),
            float(cfg.get('depth_clearance_m', .05)))
        if self.cache is None:
            self.geometry = Frustum(origin, rotation, *params)
            self.polygon = self.geometry.polygon()
        else:
            self.geometry, self.polygon = self.cache.get(origin, rotation, params)
        if doc.get('status') != 'ok':
            return
        self._evidence = (w, h, fx, fy, cx, cy, cfg, doc)
        self._valid = None

    @property
    def valid(self):
        if self._valid is None:
            self._valid = False
            try:
                self._check_evidence(*self._evidence)
            except (KeyError, TypeError, AttributeError, ValueError, OverflowError):
                pass
        return self._valid

    def _check_evidence(self, w, h, fx, fy, cx, cy, cfg, doc):
        if callable(self.depth):
            self.depth = self.depth()
        if self.depth is None:
            if cfg.get('require_depth', False):
                return
        elif self.depth.shape != (h, w) or self.depth.dtype.kind not in 'uf':
            return
        if 'objects' not in doc and '_source' in doc:
            doc = json.loads(doc['_source'])
        objects = doc['objects'] + doc.get('unknown_objects', [])
        if len(objects) >= int(cfg.get('view_max_objects', 20)):
            return
        self.occluders = []
        for obj in objects:
            x, y, z = obj['centroid']
            if not all(map(math.isfinite, (x, y, z))) or z <= 0:
                return
            if obj.get('bbox'):
                a, b, width, height = obj['bbox']
                if not all(map(math.isfinite, (a, b, width, height))) or min(width, height) <= 0:
                    return
            else:
                # Simulation and legacy detections may lack a bounding box.
                # Cap-sized foreground objects should not hide a whole tower.
                tag = (obj.get('stack') or {}).get('type', '')
                if tag:
                    w_m, h_m = .35, .90 if tag.endswith('tower') else .70
                elif obj.get('color') == 'mixed':
                    w_m = h_m = .20
                elif obj.get('color') in ('red', 'blue'):
                    w_m = h_m = .35
                else:
                    w_m, h_m = .35, .90
                width, height = fx*w_m/z, fy*h_m/z
                a, b = cx + fx*x/z - width/2, cy + fy*y/z - height/2
            self.occluders.append((z, a, b, a+width, b+height))
        self._valid = True

    def visible(self, o):
        """Whether an *unmatched* track can accumulate one clear-view miss."""
        if not self.valid:
            return False
        patch = self.geometry.patch(o['x'], o['y'], o['z'], o.get('kind', 'unknown'), self.occluders)
        if patch is None:
            return False
        if self.depth is None:
            return True
        if isinstance(self.depth, Depth):
            return clear_patch(self.depth.raw, self.depth.factor, patch)
        x0, x1, y0, y1, lower, upper = patch
        height, width = self.depth.shape
        xs = np.rint(np.linspace(x0, x1, 7)).astype(int)
        ys = np.rint(np.linspace(y0, y1, 7)).astype(int)
        if xs[0] < 0 or xs[-1] >= width or ys[0] < 0 or ys[-1] >= height:
            return False
        patch = self.depth[np.ix_(ys, xs)]
        # Require actual background in the old object's place. A nearer return,
        # a persistent object or a depth hole cannot establish free space.
        clear = np.isfinite(patch) & (patch > lower) & (patch < upper)
        return bool(np.mean(clear) >= .90)
