"""Button state and IMU calibration, independent of ROS transport."""
from collections import deque
import math
from _field_core import Engine


class Session:
    def __init__(self, field, cfg, start):
        self.field, self.cfg = field, cfg
        self.engine = Engine(cfg['imu_to_base_rpy_deg'], cfg['merge_m'], cfg['min_hits'])
        self.window = deque(maxlen=500)
        self.trail = deque(maxlen=1600)
        self.epoch = 0
        self.state = 'standby'
        self.start = start
        self.message = '等待静止校准'
        self.last = self.began = self.corrected = -1e10
        self.ready = False
        self.motion = False
        self.stop_until = -1e10

    def command(self, cmd, now):
        if cmd == 'clear':
            self.trail.clear()
        elif cmd == 'reset':
            self.engine.reset(True)
            self.state = 'standby'
            self.trail.clear()
            self.message = '已重置，等待启动'
            self.epoch += 1
            self.stop_until = -1e10
            self.window.clear()
            self.ready = False
        elif cmd == 'pause' and self.state == 'running':
            self.state = 'paused'
            self.motion = False
            self.message = '暂停中，搬运后请使用重试'
        elif cmd == 'resume' and self.state == 'paused':
            if self.motion or not self.ready or not self.fresh(now):
                self.message = '未静止或检测到移动，请重新定位'
                return
            self.engine.resume(self.last)
            self.began = self.last
            self.state = 'running'
            self.message = '已恢复'
        elif cmd in ('start','retry'):
            if cmd == 'start' and self.state != 'standby':
                return
            self.state = 'calibrating'
            self.message = '等待连续静止'
            self.engine.reset(cmd == 'start')
            self.trail.clear()
            self.epoch += 1
            self.stop_until = -1e10
            if cmd == 'retry':
                self.window.clear()
                self.ready = False
            if self.ready and self.fresh(now):
                self.initialize()
        elif cmd.startswith('select ') and cmd[7:] in self.field['starts']:
            if self.state in ('standby','paused','lost'):
                self.start = cmd[7:]
                self.message = '已选择 '+self.start

    def initialize(self):
        x,y,z,a = self.field['starts'][self.start]
        bias = [sum(row[2][i] for row in self.window)/len(self.window) for i in range(3)]
        self.engine.begin(self.last, [x,y,z], math.radians(a), self.window[-1][1], bias)
        self.state = 'running'
        self.began = self.corrected = self.last
        self.message = '已按预设起点初始化'
        self.trail.append([x,y])

    def fresh(self, now):
        return -.05 <= now-self.last <= self.cfg['max_gap']

    def check(self, now):
        if not self.fresh(now):
            self.ready = False
            self.window.clear()
            if self.state in ('running','paused'):
                self.state = 'lost'
                self.message = 'IMU 中断，停止写图，请重试'

    def imu(self, t, q, acc, gyro):
        if (not all(map(math.isfinite, [t,*q,*acc,*gyro])) or
                not .8 < math.hypot(*q) < 1.2 or t <= self.last):
            return
        acc = [v*self.cfg.get('accel_sign',1.) for v in acc]
        self.check(t)
        self.last = t
        quiet = math.hypot(*gyro) < .035 and abs(math.hypot(*acc)-9.81) < .24
        if quiet and self.window and math.dist(self.window[0][2],acc)>.22:
            self.window.clear()
        if quiet:
            self.window.append((t,q,acc))
            while len(self.window)>1 and t-self.window[1][0] >= self.cfg['stationary_seconds']:
                self.window.popleft()
        else:
            self.window.clear()
        self.ready = (len(self.window)>=5 and t-self.window[0][0]>=self.cfg['stationary_seconds'])
        if self.state == 'calibrating' and self.ready:
            self.initialize()
        elif self.state == 'running':
            stop = (self.ready and self.cfg['zupt']) or t <= self.stop_until
            self.engine.step(t, q, acc, stop)
            xy = self.engine.pose()[:2]
            if not self.trail or math.dist(xy,self.trail[-1])>.025:
                self.trail.append(xy)
        elif self.state == 'paused' and not quiet:
            self.motion = True
