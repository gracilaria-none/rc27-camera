"""Estimate XY containment in one construction site (V4 §3.5.1)."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Site:
    name: str
    x: float
    y: float
    size: float


class Placement:
    """Use the same square sites for the map and its placement decisions.

    The camera supplies a single centroid. Layers are assumed to be concentric
    and aligned with the field axes. No inference is made about contact,
    alignment of individual layers, or the other conditions for scoring.
    """

    def __init__(self, field):
        cfg = field.get('placement', {})
        self.site_size_m = float(cfg.get('site_size_m', .50))
        self.cube_size_m = float(cfg.get('cube_size_m', .35))
        self.cap_size_m = float(cfg.get('cap_size_m', .20))
        self.tolerance_m = float(cfg.get('tolerance_m', 0.))
        sizes = (self.site_size_m, self.cube_size_m, self.cap_size_m)
        if any(not math.isfinite(v) or v <= 0 for v in sizes):
            raise ValueError('placement sizes must be positive and finite')
        if not 0 <= self.tolerance_m < self.site_size_m / 2:
            raise ValueError('tolerance_m must be nonnegative and below half the site size')
        self._width = {
            'cap': self.cap_size_m,
            'cube': self.cube_size_m,
            'stack': self.cube_size_m,
            'tower': max(self.cube_size_m, self.cap_size_m),
        }
        self.sites = []
        for index, (x, y) in enumerate(field['sites'], 1):
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError('site coordinates must be finite')
            name = f'L1-{index:02d}' if index <= 6 else f'L2-{index - 6:02d}'
            self.sites.append(Site(name, x, y, self.site_size_m))
        if not self.sites:
            raise ValueError('at least one construction site is required')

        self._index = None

    @property
    def index(self):
        # The GUI only uses site outlines and does not need the tracking library.
        if self._index is None:
            from _field_core_v4 import Sites
            self._index = Sites([(s.x, s.y) for s in self.sites], [s.name for s in self.sites],
                                self.site_size_m, self.tolerance_m, self._width)
        return self._index

    def evaluate(self, x, y, kind):
        """Return placement and nominal clearance, independent of tolerance."""
        return self.index.evaluate(x, y, kind)
