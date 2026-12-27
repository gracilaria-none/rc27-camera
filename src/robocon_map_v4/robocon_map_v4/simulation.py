"""Deterministic, level-floor test fixture. No actuator or simulated sensor topics."""
from dataclasses import dataclass, replace
import math
from std_msgs.msg import String, Float64MultiArray
from _field_core_v4 import Engine, Writer
from .inputs import CODES, COLORS, STACKS, json_rows, matrix_rows


SIM_INTRINSICS = dict(width=640, height=480, fx=400., fy=400., cx=319.5, cy=239.5)
_TAGS = {v: k for k, v in CODES.items()}

# Site index, matrix code, horizontal offset (m) and tower base/middle colors.
_EXAMPLES = (
    (0, 1, 0., ()), (1, 20, .14, ()), (2, 2, -.74, ()),
    (3, 24, 0., ('blue', 'red')), (4, 0, 0., ()), (5, 25, 0., ('red', 'blue')),
    (6, 3, .02, ()), (7, 0, 0., ('red', 'blue')), (9, 21, -.15, ()),
)


@dataclass(frozen=True)
class _Prop:
    """Scene truth stays independent of track IDs and observed coordinates."""
    x: float
    y: float
    floor: float
    code: int
    lower: tuple = ()
    uncolored: str = ''

    @property
    def z(self):
        height = (.50 if self.code in (24, 25) or self.uncolored == 'tower'
                  else .35 if self.code in STACKS or self.uncolored == 'stack'
                  else .10 if self.code == 3 or self.uncolored == 'cap' else .175)
        return self.floor + height

    def detection(self, centroid):
        tag = _TAGS.get(self.code, '')
        if self.uncolored in ('stack', 'tower'):
            tag = 'unknown-' + self.uncolored
        color = {1: 'red', 2: 'blue', 3: 'mixed', 20: 'mixed', 21: 'mixed',
                 22: 'blue', 23: 'red', 24: 'red', 25: 'blue'}.get(self.code, 'unknown')
        matches = {'cube': ['red', 'blue'], 'cap': ['mixed']}.get(self.uncolored, [])
        return dict(centroid=centroid, confidence=.92, size_matches=matches,
                    shape='cube' if self.code or self.uncolored else 'unknown', color=color,
                    stack=dict(type=tag, layers=STACKS.get(self.code, self.lower),
                               tower_color=color if tag.endswith('tower') else ''))


class Simulation:
    def __init__(self,node):
        self.node = node
        self.writer = Writer()
        self.epoch = -1
        self.action = ''
        self.t = node.now()
        self.index = 0
        # Fixed reference for the virtual cameras. Never reset the robot's IMU
        # integration or history to obtain a second view of the playing field.
        self.projector = Engine([0., 0., 0.], node.cfg['merge_m'], node.cfg['min_hits'])
        self.projector.begin(0., [0., 0., 0.], 0., [0., 0., 0., 1.], [0., 0., 9.80665])
        self.reset()

    def reset(self, preserve=False):
        s = self.node.session
        self.epoch = s.epoch
        self.x,self.y,self.z,deg = s.field['starts'][s.start]
        self.a = math.radians(deg)
        self.action = ''
        self.i = 0
        if preserve:
            return
        self.showcase = False
        self._scenes = {True: [], False: []}
        self._undo = {}
        for code, forward, right in [(1, 1.40, .12), (3, 1.98, .68), (21, 2.65, .95),
                                     (24, 2.95, -.05), (2, 1., 1.6)]:
            if s.start.startswith('B') != s.start.endswith('3'):
                right = -right
            x, y = self._world(forward, right)
            self.scene.append(_Prop(x, y, self.z, code, ('blue', 'red') if code == 24 else ()))
        for site, code, offset, layers in _EXAMPLES:
            if site < len(s.field['sites']):
                x, y = s.field['sites'][site]
                x += offset
                self._scenes[True].append(_Prop(x, y, self._floor(x, y), code, layers,
                                               'tower' if not code and layers else ''))

    @property
    def scene(self):
        return self._scenes[self.showcase]

    def _world(self, forward, right):
        return (self.x + forward*math.cos(self.a) + right*math.sin(self.a),
                self.y + forward*math.sin(self.a) - right*math.cos(self.a))

    def _floor(self, x, y):
        return max((z for a, b, w, z in self.node.session.field['platforms']
                    if a <= x <= a+w and b <= y <= b+w), default=0.)

    def _optical(self, obj):
        ox, oy, oz = self.node.cfg['camera_xyz']
        dx, dy = obj.x-self.x, obj.y-self.y
        return (dx*math.sin(self.a) - dy*math.cos(self.a) + oy, self.z + oz - obj.z,
                dx*math.cos(self.a) + dy*math.sin(self.a) - ox)

    def _in_view(self, obj):
        right, down, front = self._optical(obj)
        return (front > .08 and abs(right) < front*.8 and abs(down) < front*.6
                and math.hypot(front, right, down) <= self.node.cfg['max_range'])

    def picked(self, o, remaining):
        """Update the simulator after a confirmed pick, without touching other props."""
        def distance(obj):
            return math.hypot(obj.x-o['x'], obj.y-o['y'])
        nearest = min(self.scene, key=distance, default=None)
        if nearest is None or distance(nearest) > .25:
            return
        if remaining is None:
            self.scene.remove(nearest)
            return
        code = remaining['code']
        lower = tuple(remaining['layers'][:2]) if remaining['kind'] == 'stack' else ()
        # A matrix-only observer lacks tower body colors. The virtual camera
        # can resolve the revealed pair on its next frame.
        if not code and nearest.lower and remaining['kind'] == 'stack':
            lower = nearest.lower
            code = CODES.get('-'.join(lower), 0)
        self.scene[self.scene.index(nearest)] = replace(
            nearest, code=code, lower=lower, uncolored='' if code else remaining['kind'])

    def _free_prop(self, code, *, dropped=False):
        if self.showcase:
            sites = self.node.session.field['sites']
            positions = [(x + d, y) for d in ((.79, -.79, 0.) if dropped else (0., .79, -.79))
                         for x, y in sites]
        else:
            positions = [self._world(f, r) for f in (2.22, 1.7, 2.95, 1.3, 3.3)
                         for r in (1.23, -1.23, .12, -.12, .75, -.75)]
        for x, y in positions:
            if not (.2 <= x <= 10.8 and .2 <= y <= 10.8):
                continue
            if any(math.hypot(a.x-x, a.y-y) < .50 for a in self.scene):
                continue
            obj = _Prop(x, y, self._floor(x, y) if self.showcase else self.z, code)
            if self.showcase or self._in_view(obj):
                return obj

    def drop(self, item):
        """A drop only changes the scene. Re-detection must create the map entry."""
        obj = self._free_prop(COLORS.get(item, 0), dropped=True)
        if obj is not None:
            self.scene.append(obj)
            return obj.x, obj.y

    def change(self):
        """Toggle an external scene edit, preserving other picks and drops."""
        if self.showcase in self._undo:
            for old, new in reversed(self._undo.pop(self.showcase)):
                if new is None:
                    if all(math.hypot(a.x-old.x, a.y-old.y) > .4 for a in self.scene):
                        self.scene.append(old)
                elif new in self.scene:
                    if old is None:
                        self.scene.remove(new)
                    else:
                        self.scene[self.scene.index(new)] = old
            return
        visible = [a for a in self.scene if self.showcase or self._in_view(a)]
        changes = []
        if visible:
            # The first red cube is centrally visible at R1. The farther stack
            # is partly occluded by the two-color cap and must not be erased.
            removed = next((a for a in visible if a.code == 1), visible[0])
            # Reserve the old location until a new one has been chosen.
            for obj in visible:
                if obj == removed:
                    continue
                if obj.code == (2 if self.showcase else 21):
                    changes.append((obj, replace(obj, code=1 if self.showcase else 22)))
                elif obj.code == (20 if self.showcase else 24):
                    changes.append((obj, replace(obj, code=2 if self.showcase else 20, lower=())))
        added = self._free_prop(23)
        if visible:
            changes.append((removed, None))
        if added:
            changes.append((None, added))
        for old, new in changes:
            if old is None:
                self.scene.append(new)
            elif new is None:
                self.scene.remove(old)
            else:
                self.scene[self.scene.index(old)] = new
        self._undo[self.showcase] = changes

    def control(self,cmd):
        if self.epoch!=self.node.session.epoch:
            self.reset(preserve=cmd=='retry')
        elif cmd.startswith('select ') and self.node.session.state=='standby':
            self.reset()
        if cmd == 'demo' and self.node.session.state == 'running' and not self.action:
            self.showcase = not self.showcase
            self.node.session.engine.clear_tracks()
            self.node.reason = ''
            self.node.session.message = '多视角区域示例' if self.showcase else '已恢复随车模拟'
            return
        if cmd=='pause':
            if self.action:
                self.node.session.motion = True
            self.action = ''
        if (cmd in ('forward','left','right') and not self.action
                and self.node.session.state=='running'):
            if cmd=='forward' and not (0<=self.x+.5*math.cos(self.a)<=11
                                        and 0<=self.y+.5*math.sin(self.a)<=11):
                self.node.session.message='已到场地边界'
                return
            self.action = cmd
            self.i = 0

    def step(self):
        n = self.node
        s = n.session
        self.index += 1
        self.t = n.now()
        # One-second move with smooth zero velocity endpoints.
        accel = omega = 0.
        if s.state!='running':
            self.action = ''
        if self.action:
            self.i += 1
            dt = self.t-self.started if self.i>1 else 0.
            if self.i==1:
                self.started = self.t
                self.prev = 0.
            u = min(dt,1.)
            fraction = u-math.sin(2*math.pi*u)/(2*math.pi)
            delta = fraction-self.prev
            self.prev = fraction
            if self.action=='forward':
                self.x += .5*math.cos(self.a)*delta
                self.y += .5*math.sin(self.a)*delta
                accel = math.pi*math.sin(2*math.pi*u)
            else:
                turn = math.pi/4*(1 if self.action=='left' else -1)
                self.a += turn*delta
                omega = turn*(1-math.cos(2*math.pi*u))
            if u>=1:
                self.action = ''
        if not self.action:
            s.stop_until = self.t
        q = [0.,0.,math.sin(self.a/2),math.cos(self.a/2)]
        s.imu(self.t,q,[accel,0.,9.80665],[0.,0.,omega])
        n.count += 1
        if s.state=='running' and self.index%5==0:
            self.observe()

    def _matrix(self, obj, right, down, front):
        cfg = self.node.cfg
        angle = math.atan2(front, right) - math.radians(cfg['matrix_reference_deg'])
        return [float(obj.code), math.hypot(front, right, down),
                math.degrees(angle) if cfg['matrix_degrees'] else angle]

    def _doc(self, objects):
        return dict(objects=objects, frame_id=self.node.cfg['camera_frame'] or 'camera_color_optical_frame',
                    status='ok', intrinsics=SIM_INTRINSICS, image=dict(width=640, height=480),
                    stamp=dict(sec=int(self.t), nanosec=int((self.t % 1)*1e9)))

    def observe(self):
        if self.showcase:
            self.observe_examples()
            return
        objects, mat = [], []
        for obj in self.scene:
            if self._in_view(obj):
                point = self._optical(obj)
                if self.node.source == 'matrix':
                    mat.extend(self._matrix(obj, *point))
                else:
                    objects.append(obj.detection(point))
        if self.node.source == 'matrix':
            self.node.matrix(Float64MultiArray(data=mat))
        else:
            self.node.detections(String(data=self.writer.encode(self._doc(objects))))

    def observe_examples(self):
        """Project one bounded virtual view per site, including empty sites."""
        n = self.node
        sites, cfg = n.session.field['sites'], n.cfg
        projected = []
        front = 1.5
        dh = cfg['matrix_height_delta_m']

        def covers(site, x, y):
            # Clip each virtual camera to a calibrated patch around its own
            # site. Neighboring patches and the space between are independent.
            dx, dy = x-site[0], y-site[1]
            return (abs(dx) <= 1.0 and abs(dy) <= .4 and abs(dx) < .8*(front+dy)
                    and math.hypot(dx, front+dy, dh) <= cfg['max_range'])

        for obj in self.scene:
            site = next((s for s in sites if covers(s, obj.x, obj.y)), None)
            if site is None:
                continue
            x, y = site
            point = (obj.x-x, -dh, obj.y-y+front)
            camera = [x, y-front, obj.z-dh]
            if n.source == 'matrix':
                rows = matrix_rows(self._matrix(obj, *point), cfg)
            else:
                _, rows = json_rows(self._doc([obj.detection(point)]), cfg)
            projected.extend(self.projector.project(0., rows, camera, [0., 0., 90.]))
        # The union of isolated views cannot be shown as a single camera cone.
        n.view_polygon = []
        n.update_map(self.t, projected, visible=lambda o: any(covers(s, o['x'], o['y']) for s in sites))
        n.last_frame = self.t
        n.frames += 1
