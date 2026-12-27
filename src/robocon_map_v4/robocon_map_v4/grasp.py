"""Associate one confirmed pick with one map track, without controlling the robot."""
import math

from .inputs import CODES, COLORS, SHAPES, describe


def remainder(obj, cfg):
    """Return the remaining observation's code, height and optional layer IDs."""
    if obj['kind'] in ('cube', 'cap'):
        return None
    layers = obj['layers'][:-1]
    colors = [COLORS.get(c, 0) for c in layers]
    edge = cfg.cube_size_m
    if obj['kind'] == 'tower':
        # The detector reports the mean of the three layer centres.
        delta = (2*edge + cfg.cap_size_m/2 - edge) / 3
        code = CODES.get('-'.join(layers), 0)
        detail = [SHAPES.index('stack'), *colors] if not code else [0, 0, 0]
    elif obj['kind'] == 'stack':
        code, delta = colors[0], edge/2
        detail = [0, 0, 0] if code else [SHAPES.index('cube'), 0, 0]
    else:
        raise ValueError('unknown target shape')
    kind, name, layers = describe(code, *detail)
    return dict(obj, code=code, z=obj['z']-delta, kind=kind, name=name, layers=layers,
                detail=detail)


class Grasp:
    """A command selects the pre-lift object. Repeated levels never count as picks."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.radius = float(cfg.get('grasp_radius_m', .16))
        self.timeout = float(cfg.get('grasp_timeout_s', .8))
        self.ttl = float(cfg.get('grasp_target_s', 8.))
        self.offset = cfg.get('grasp_xy_base', [])
        if (not all(0 < n < math.inf for n in (self.radius, self.timeout, self.ttl))
                or (self.offset and (len(self.offset) != 2 or not all(map(math.isfinite, self.offset))))):
            raise ValueError('invalid grasp parameters')
        self.reset()

    def reset(self):
        self.target = None
        self.selected_at = self.last_signal = -math.inf
        self.status = 'UNKNOWN'
        self.item = ''
        self.message = '等待指定目标'
        self.locked = self.pending = self.manual = self.local_sim = False
        self.lifted = None

    def reset_map(self):
        """Changing the localization origin does not start a new physical lift."""
        locked = self.locked and not self.local_sim
        lifted = self.lifted if not self.local_sim else None
        self.reset()
        self.locked, self.lifted = locked, lifted
        if locked:
            self.message = '请先结束上一轮试提'

    def release(self):
        """A pre-lift false resets the previous pick, not a freshly selected target."""
        if self.locked or self.lifted:
            self.target = None
            self.item = ''
            self.message = '等待指定目标'
            self.manual = False
        self.status = 'UNKNOWN'
        self.locked = self.pending = self.local_sim = False
        self.lifted = False

    def select(self, now, objects, *, ident=None, point=None):
        if self.locked:
            self.message = '请先结束上一轮试提'
            return False
        self.manual = True
        self.target = None
        if ident == 0:
            self.message = '已取消目标'
            return False
        if point is not None and not all(map(math.isfinite, point)):
            self.message = '抓取坐标无效'
            return False
        choices = [o for o in objects if o['current'] and
                   (o['id'] == ident if point is None else
                    math.dist((o['x'], o['y']), point) <= self.radius)]
        if len(choices) != 1:
            self.message = '多个候选，请指定编号' if choices else '未找到有效目标'
            return False
        if choices[0]['kind'] == 'unknown':
            self.message = '层数未知，未扣除'
            return False
        self.target, self.selected_at = choices[0], now
        self.message = f"已指定 #{self.target['id']:02d}"
        self.item = ''
        return True

    def auto(self, now, objects, pose):
        if self.offset and not self.manual and not self.locked:
            f, l = self.offset
            x, y, _, yaw = pose[:4]
            c, s = math.cos(yaw), math.sin(yaw)
            self.select(now, objects, point=(x+c*f-s*l, y+s*f+c*l))

    def expire(self, now):
        if self.target and not self.locked and now-self.selected_at > self.ttl:
            self.target = None
            self.message = '目标已过期，请重新指定'
        if not self.local_sim and now-self.last_signal > self.timeout and self.status != 'UNKNOWN':
            self.status = 'UNKNOWN'
            self.message = '抓取信号超时'

    def feedback(self, status, now, active):
        """Return an action only on a new transition. UNKNOWN never rearms."""
        self.expire(now)
        if status not in ('GRASPED', 'NOT_GRASPED', 'DROPPED', 'UNKNOWN'):
            return None
        if self.lifted is False and status != 'UNKNOWN':
            return None
        self.last_signal = now
        previous = self.status
        self.status = status
        if status == 'DROPPED':
            if self.pending:
                return None
            self.pending = self.locked = True
            self.message = '掉落待复核'
            return 'dropped'
        if self.pending:
            return None
        if status == 'NOT_GRASPED':
            self.lifted = True
            self.message = '抓取后信号冲突，等待复核' if self.locked else '空抓，地图保留'
        if status == 'GRASPED' and self.locked and previous != status and self.item:
            self.message = '已恢复抓稳，未重复扣除'
        if status != 'GRASPED' or self.locked:
            return None
        self.locked = True
        if not active:
            self.message = '定位无效，未修改地图'
        elif not self.target:
            if not self.manual:
                self.message = '未关联目标，未扣除'
        else:
            self.item = ('双色塔顶' if self.target['kind'] in ('tower', 'cap') else
                         {'red': '红单块', 'blue': '蓝单块'}.get(self.target['layers'][-1], '未定色单块'))
            return 'picked'
        return None

    def state(self, now):
        self.expire(now)
        return dict(status=self.status, target_id=self.target['id'] if self.target else 0,
                    item=self.item, message=self.message, held=self.status == 'GRASPED' and not self.pending,
                    drop_pending=self.pending)
