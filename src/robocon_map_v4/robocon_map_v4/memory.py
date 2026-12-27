"""Maintain one map across camera views and confirmed pick events."""
from collections import deque
import math

from .grasp import remainder
from .inputs import describe
from _field_core_v4 import Measurements


class Memory:
    def __init__(self, session, placement):
        self.engine = session.engine
        self.placement = placement
        cfg = session.cfg
        self.gap = float(cfg.get('revisit_gap_s', .35))
        self.changes = int(cfg.get('change_frames', 3))
        self.losses = int(cfg.get('missing_frames', 6))
        self.guard = float(cfg.get('grasp_guard_s', .8))
        self.radius = float(cfg['merge_m'])
        if (min(self.changes, self.losses) < 1 or not 0 < self.gap < math.inf
                or not 0 <= self.guard < math.inf or not 0 < self.radius < math.inf):
            raise ValueError('invalid map update thresholds')
        self.events = deque(maxlen=12)
        self.guards = []
        self.reset()

    def interrupt(self):
        self.misses = {}
        self.last = -math.inf
        self.engine.interrupt()

    def reset(self):
        self.interrupt()
        self.events.clear()
        self.guards.clear()
        self.known = {}

    def snapshot(self, now, active=True):
        return self.engine.snapshot(now, active, self.placement.index, describe)

    def event(self, now, action, o, message):
        self.events.append(dict(stamp=now, action=action, id=o['id'] if o else 0,
                                x=o['x'] if o else None, y=o['y'] if o else None,
                                message=message))

    def pick(self, now, target):
        """Never take a second layer if the camera already saw the change."""
        ident = target['id']
        obj = self.known.get(ident)
        if obj is None:
            return False, None, '原目标已消失，未重复扣除'
        if (obj['kind'] != target['kind'] or obj['layers'] != target['layers']
                or math.hypot(obj['x']-target['x'], obj['y']-target['y']) > self.radius):
            return False, None, '原目标已变化，未重复扣除'
        after = remainder(obj, self.placement)
        if after is None:
            self.engine.erase_track(ident)
            self.known.pop(ident)
            result = '已移除'
        else:
            self.engine.set_layers(ident, after['code'], after['z'], after.pop('detail'))
            self.known[ident] = after
            result = '剩余' + after['name']
        self.misses.pop(ident, None)
        self.guards.append((now+self.guard, obj['x'], obj['y'], after))
        self.event(now, 'picked', obj, f"抓取 #{ident:02d} {obj['name']}，{result}")
        return True, after, result

    def update(self, t, rows, visible=None):
        if t <= self.last:
            return
        if t-self.last > self.gap:
            self.interrupt()
        self.last = t
        if self.guards:
            self.guards = [g for g in self.guards if t < g[0]]
            if self.guards and isinstance(rows, Measurements):
                rows = rows.rows
        # Do not recreate what the gripper just took from a delayed camera frame.
        # A lower layer, when present, can still be confirmed immediately.
        for _, x, y, after in self.guards:
            rows = [r for r in rows if math.hypot(r[1]-x, r[2]-y) > self.radius
                    or (after is not None and r[0] == after['code'] and r[0] != 0)]
        if isinstance(rows, Measurements):
            self.engine.update_batch(t, rows, self.changes, self.gap)
        else:
            self.engine.update(t, rows, self.changes, self.gap)
        # Event matching never consumes provisional tracks or placement totals.
        confirmed, _ = self.engine.snapshot(t, True, self.placement.index, describe, True)
        for o in confirmed:
            ident = o['id']
            old = self.known.get(ident)
            if o['age'] == 0:
                self.misses.pop(ident, None)
                if old is None:
                    self.event(t, 'added', o, f"新增 #{ident:02d} {o['name']}")
                elif o['kind'] != old['kind'] or o['layers'] != old['layers']:
                    self.event(t, 'changed', o, f"#{ident:02d} {old['name']} → {o['name']}")
                elif o['placement'] != old['placement'] or o['site'] != old['site']:
                    self.event(t, 'changed', o, f"#{ident:02d} {o['name']} 位置变化")
                self.known[ident] = o
            elif (visible is not None and not any(math.hypot(o['x']-x, o['y']-y) < self.radius
                                                  for _, x, y, _ in self.guards)
                  and visible(o)):
                self.misses[ident] = self.misses.get(ident, 0)+1
                if self.misses[ident] >= self.losses:
                    self.engine.erase_track(ident)
                    self.known.pop(ident, None)
                    self.misses.pop(ident)
                    self.event(t, 'removed', o, f"复查移除 #{ident:02d} {o['name']}")
            else:
                self.misses.pop(ident, None)
