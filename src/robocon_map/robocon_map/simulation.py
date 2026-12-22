"""Deterministic, level-floor test fixture. No actuator or simulated sensor topics."""
import json
import math
from std_msgs.msg import String, Float64MultiArray
from .inputs import CODES


class Simulation:
    def __init__(self,node):
        self.node = node
        self.epoch = -1
        self.action = ''
        self.t = node.now()
        self.index = 0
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
        self.scene = []
        for k,f,l,h in [(1,1.40,-.12,.175),(3,1.98,-.68,.10),
                        (21,2.65,-.95,.35),(24,2.95,.05,.5),(2,1,-1.6,.175)]:
            if s.start.startswith('B'):
                l = -l
            if s.start.endswith('3'):
                l = -l
            self.scene.append((k,self.x+f*math.cos(self.a)-l*math.sin(self.a),
                               self.y+f*math.sin(self.a)+l*math.cos(self.a),self.z+h))

    def control(self,cmd):
        if self.epoch!=self.node.session.epoch:
            self.reset(preserve=cmd=='retry')
        elif cmd.startswith('select ') and self.node.session.state=='standby':
            self.reset()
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

    def observe(self):
        n = self.node
        c = n.cfg
        ox,oy,oz = c['camera_xyz']
        objects,mat = [],[]
        for code,x,y,z in self.scene:
            dx,dy = x-self.x,y-self.y
            front = dx*math.cos(self.a)+dy*math.sin(self.a)-ox
            right = dx*math.sin(self.a)-dy*math.cos(self.a)+oy
            down = self.z+oz-z
            if front<.08 or abs(right)>front*.8 or math.hypot(front,right,down)>c['max_range']:
                continue
            kind = next((k for k,v in CODES.items() if v==code),'')
            objects.append(dict(centroid=[right,down,front],confidence=.92,
                                stack={'type':kind},color={1:'red',2:'blue',3:'mixed'}.get(code,'')))
            angle = math.atan2(front,right)-math.radians(c['matrix_reference_deg'])
            mat.extend([float(code),math.hypot(front,right,down),
                        math.degrees(angle) if c['matrix_degrees'] else angle])
        if n.source=='matrix':
            n.matrix(Float64MultiArray(data=mat))
        else:
            doc = dict(objects=objects,frame_id=c['camera_frame'] or 'camera_color_optical_frame',
                       stamp=dict(sec=int(self.t),nanosec=round((self.t%1)*1e9)))
            n.detections(String(data=json.dumps(doc)))
