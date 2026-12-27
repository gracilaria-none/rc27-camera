from collections import deque
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from sensor_msgs.msg import Imu, Image
from std_msgs.msg import String, Bool, Float64MultiArray, Int32
import yaml
from _field_core_v4 import Decoder, Measurements, Writer

from .inputs import CODES, COLORS, json_rows, matrix_rows, stamp
from .session import Session
from .grasp import Grasp
from .memory import Memory
from .visibility import View, depth_view, GeometryCache
from .placement import Placement


def vec(v):
    return [v.x,v.y,v.z]


def angles(q):
    x,y,z,w = q.x,q.y,q.z,q.w
    if not .999 < math.hypot(x,y,z,w) < 1.001:
        raise ValueError('quaternion')
    return [math.degrees(a) for a in (
        math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
        math.asin(max(-1,min(1,2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))]


def config(path):
    with open(path,encoding='utf8') as stream:
        return yaml.safe_load(stream)


class Mapper(Node):
    def __init__(self):
        super().__init__('robocon_map_v3')
        directory = Path(get_package_share_directory('robocon_map_v4'))/'config'
        param = lambda k,v: self.declare_parameter(k,v).value
        self.cfg = c = config(param('config',str(directory/'system.yaml')))
        field = config(param('field',str(directory/'field.yaml')))
        self.placement = Placement(field)
        c['camera_prefix'] = param('camera_prefix', '') or c['camera_prefix']
        self.mode = param('mode','sim')
        self.source = param('source','detections')
        self.arm = param('arm','fixed')
        if self.mode not in ('sim','live') or self.source not in ('matrix','detections'):
            raise ValueError('mode/source')
        if self.arm not in ('fixed','dynamic'):
            raise ValueError('arm')
        self.sim = self.mode == 'sim'
        if self.sim:
            c.update(imu_to_base_rpy_deg=[0,0,0], camera_rpy_deg=[0,0,0],
                     camera_xyz=[.18,0,.55], accel_sign=1, zupt=False)
        self.session = s = Session(field,c,param('start','R1'))
        if s.start not in field['starts']:
            raise ValueError('unknown start')
        self.memory = Memory(s, self.placement)
        self.grasp = Grasp(c)
        self.view_polygon = []
        self.geometry_cache = GeometryCache()
        self.depth_frames = deque(maxlen=12)
        self.depth_seen = False
        self.pending_frames = deque()
        self.depth_sub = None
        self.tx = deque(maxlen=128)
        self.enabled = self.sim or c['fixed_camera_ready']
        self.last_frame = -1e10
        self.yolo_count = 0
        self.yolo_time = -1e10
        self.last_fix = -1e10
        self.dropped = self.count = self.frames = 0
        self.hz = self.fps = 0
        self.sample = time.monotonic()
        self.reason = ''
        self.decoder = Decoder(CODES, COLORS, c['camera_frame'], c['max_range'])
        self.writer = Writer()
        self.pose_message = PoseStamped()
        self.pose_message.header.frame_id = 'map'
        self.status = self.create_publisher(String,'~/state',1)
        self.objects = self.create_publisher(String,'~/objects',1)
        self.grasp_pub = self.create_publisher(String, '~/grasp_state', 1)
        self.create_subscription(Int32, '~/grasp_target', lambda m: self.select(ident=m.data), 10)
        self.create_subscription(PointStamped, '~/grasp_point', self.point, 10)
        self.create_subscription(String, c.get('grasp_status_topic', '/grasp/status'),
                                 lambda m: self.result(m.data.strip()), 10)
        self.create_subscription(Bool, c.get('grasp_lifted_topic', '/grasp/lifted'), self.lift, 10)
        self.pose_pub = self.create_publisher(PoseStamped,'~/robot_pose',1)
        self.create_subscription(String,'~/command',self.command,10)
        self.create_subscription(Bool,'~/start',lambda m: self.control('start') if m.data else None,1)
        if self.sim:
            from .simulation import Simulation
            self.demo = Simulation(self)
            self.create_timer(.01,self.demo.step)
        else:
            self.create_subscription(Imu,c['imu_topic'],self.imu,SENSOR)
            # Reserve optical observations from a future YOLO adapter. They never
            # create map tracks without a depth measurement.
            self.create_subscription(String,'~/yolo_2d',self.yolo,SENSOR)
            prefix = c['camera_prefix'].rstrip('/')
            if self.source=='matrix':
                self.create_subscription(Float64MultiArray,prefix+'/object_matrix',self.matrix,SENSOR)
            else:
                self.create_subscription(String,prefix+'/detections',self.detections,SENSOR)
                if c.get('depth_topic'):
                    self.depth_sub = self.create_subscription(Image, c['depth_topic'], self.depth, SENSOR)
                    self.create_timer(.01, self.flush_frames)
            self.create_subscription(TransformStamped,'~/camera_mount',self.mount,SENSOR)
            self.create_subscription(Bool,'~/camera_ready',self.enable,1)
            self.create_subscription(Bool,'~/stationary',self.stop,1)
            self.create_subscription(PoseStamped,'~/correction',self.fix,SENSOR)
        self.create_timer(.1,self.publish)
        self.get_logger().info(f'{self.mode} / {self.source} / {s.start}')

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def command(self,msg):
        self.control(msg.data.strip())

    def live_tracks(self, now):
        s = self.session
        return self.memory.snapshot(now, s.state == 'running' and s.fresh(now))[0]

    def select(self, **kwargs):
        now = self.now()
        return self.grasp.select(now, self.live_tracks(now), **kwargs)

    def point(self, msg):
        if msg.header.frame_id != 'map' or abs(self.now()-stamp(msg.header)) > self.cfg['max_age']:
            self.select(ident=0)
            if not self.grasp.locked:
                self.grasp.message = '抓取点时间或坐标系无效'
            return
        self.select(point=(msg.point.x, msg.point.y))

    def lift(self, msg):
        if not msg.data:
            self.grasp.release()
        elif not self.grasp.lifted:
            self.grasp.lifted = True
            now = self.now()
            self.grasp.auto(now, self.live_tracks(now), self.session.engine.pose())

    def result(self, status, simulated=False):
        now, g, s = self.now(), self.grasp, self.session
        active = s.state == 'running' and s.fresh(now)
        if status == 'GRASPED' and active and g.lifted is not False and not g.locked and not g.manual:
            g.auto(now, self.live_tracks(now), s.engine.pose())
        g.local_sim = simulated
        action = g.feedback(status, now, active)
        if action == 'picked':
            changed, remaining, g.message = self.memory.pick(now, g.target)
            if self.sim and changed:
                self.demo.picked(g.target, remaining)
        elif action == 'dropped':
            self.memory.event(now, 'dropped', None, '掉落待复核，等待重新观测')
            if self.sim and active and g.target and g.item:
                item = 'mixed' if g.target['kind'] in ('cap', 'tower') else g.target['layers'][-1]
                self.demo.drop(item)

    def control(self, cmd):
        s = self.session
        op, _, value = cmd.partition(' ')
        if op in ('pick', 'miss', 'drop', 'change'):
            if not self.sim or s.state != 'running':
                return
            if op == 'change':
                self.demo.change()
            elif op == 'drop':
                if self.grasp.state(self.now())['held']:
                    self.result('DROPPED', simulated=True)
            else:
                try:
                    ident = int(value)
                except ValueError:
                    return
                self.grasp.reset()
                if self.select(ident=ident):
                    self.result('GRASPED' if op == 'pick' else 'NOT_GRASPED', simulated=True)
            return
        before = s.epoch
        s.command(cmd, self.now())
        if s.epoch != before:
            self.last_frame = self.last_fix = -1e10
            self.tx.clear()
            self.depth_frames.clear()
            self.pending_frames.clear()
            self.view_polygon = []
            self.reason = ''
            self.grasp.reset_map()
            if cmd == 'retry':
                self.memory.interrupt()
            else:
                self.memory.reset()
        elif cmd in ('pause', 'resume'):
            self.pending_frames.clear()
            self.memory.interrupt()
            self.view_polygon = []
        if self.sim:
            previous = self.demo.showcase
            self.demo.control(cmd)
            if self.demo.showcase != previous:
                self.memory.reset()
                self.grasp.reset_map()
                self.view_polygon = []

    def enable(self, msg):
        self.enabled = msg.data
        if not self.enabled:
            self.pending_frames.clear()
            self.memory.interrupt()
            self.view_polygon = []

    def depth(self, msg):
        self.depth_seen = True
        self.depth_frames.append((stamp(msg.header), msg))
        self.flush_frames()

    def flush_frames(self):
        # The JSON commonly overtakes a larger Image on DDS. Match in order,
        # preferring an exact timestamp before accepting the nearest sample.
        while self.pending_frames:
            deadline, t, rows, doc = self.pending_frames[0]
            if (time.monotonic() < deadline and len(self.pending_frames) < 6
                    and not any(ts >= t-1e-6 for ts, _ in self.depth_frames)):
                break
            self.pending_frames.popleft()
            self.observe(t, rows, doc)

    def aligned_depth(self, t, doc):
        if not self.depth_seen:
            return None
        # Never fall back to weaker image-only evidence after a depth stream fails.
        if self.depth_frames:
            ts, msg = min(self.depth_frames, key=lambda pair: abs(pair[0]-t))
            if (abs(ts-t) <= self.cfg.get('depth_sync_s', .04)
                    and (not msg.header.frame_id or msg.header.frame_id == doc.get('frame_id'))):
                try:
                    return depth_view(msg, self.cfg.get('depth_scale', 0.))
                except (ValueError, TypeError, BufferError):
                    pass
        return np.empty((0, 0))

    def stop(self,msg):
        self.session.stop_until = self.now()+.15 if msg.data else -1e10

    def imu(self,msg):
        q = msg.orientation
        if msg.orientation_covariance[0] == -1 or msg.linear_acceleration_covariance[0] == -1:
            return
        t = stamp(msg.header)
        if abs(self.now()-t) > self.cfg['max_gap']:
            return
        s, cfg = self.session, self.cfg
        a, g = msg.linear_acceleration, msg.angular_velocity
        result = None
        if s.state == 'running' and 0 < t-s.last <= cfg['max_gap'] and math.isfinite(t):
            result = s.engine.running_sample(
                t, q.x, q.y, q.z, q.w, a.x, a.y, a.z, g.x, g.y, g.z,
                cfg.get('accel_sign', 1.), cfg['stationary_seconds'], cfg['zupt'], t <= s.stop_until)
        if result is None:
            s.imu(t, [q.x,q.y,q.z,q.w], vec(a), vec(g))
        else:
            s.last = t
            s.ready, _, x, y = result
            s.append_position(x, y)
        self.count += 1

    def mount(self,msg):
        if msg.header.frame_id!='base_link' or msg.child_frame_id!='camera_link':
            return
        try:
            self.tx.append((stamp(msg.header),vec(msg.transform.translation),angles(msg.transform.rotation)))
        except ValueError:
            self.tx.clear()

    def fix(self,msg):
        t = stamp(msg.header)
        pos = vec(msg.pose.position)
        s = self.session
        if (s.state!='running' or msg.header.frame_id!='map' or t<=self.last_fix
                or not all(map(math.isfinite,pos)) or abs(self.now()-t)>self.cfg['max_age']):
            return
        try:
            s.engine.correct(t,pos,math.radians(angles(msg.pose.orientation)[2]))
            self.memory.interrupt()
            self.last_fix = s.corrected = t
            self.reason = ''
        except (IndexError,ValueError):
            self.drop('校正时间或姿态无效')

    def drop(self,reason):
        self.memory.interrupt()
        self.view_polygon = []
        self.dropped += 1
        self.reason = reason

    def yolo(self,msg):
        try:
            items = json.loads(msg.data)['objects']
            if isinstance(items,list):
                self.yolo_count = len(items)
                self.yolo_time = self.now()
        except (KeyError,ValueError,TypeError):
            self.drop('YOLO 输入格式无效')

    def detections(self,msg):
        try:
            decoded = self.decoder.decode(msg.data)
            if decoded is None:
                doc = json.loads(msg.data)
                if doc.get('status', 'ok') != 'ok':
                    return self.drop('相机检测状态无效')
                t, rows = json_rows(doc, self.cfg)
            else:
                t, rows, doc = decoded
            if (not self.depth_seen and self.depth_sub is not None
                    and self.count_publishers(self.depth_sub.topic_name)):
                self.depth_seen = True
            if self.depth_seen and (self.pending_frames or not self.depth_frames or
                                    self.depth_frames[-1][0] < t-1e-6):
                deadline = time.monotonic() + min(.06, self.cfg.get('depth_sync_s', .04))
                self.pending_frames.append((deadline, t, rows, doc))
                self.flush_frames()
            else:
                self.observe(t, rows, doc)
        except (KeyError,ValueError,TypeError,AttributeError,OverflowError):
            self.drop('检测格式或相机坐标系无效')

    def matrix(self,msg):
        try:
            self.observe(self.session.last,matrix_rows(msg.data,self.cfg))
        except (ValueError,TypeError):
            self.drop('矩阵格式无效')

    def observe(self,t,rows,doc=None):
        s,c = self.session,self.cfg
        if s.state!='running':
            return
        if not self.sim and not s.fresh(self.now()):
            s.check(self.now())
            return
        if t<s.began or t<=self.last_frame or (not self.sim and abs(self.now()-t)>c['max_age']):
            return self.drop('检测过期或乱序')
        xyz,rot = c['camera_xyz'],c['camera_rpy_deg']
        if not self.sim and self.arm=='dynamic':
            nearest = min(self.tx, key=lambda entry: abs(t-entry[0]), default=None)
            if nearest is None or abs(t-nearest[0])>.04:
                return self.drop('没有同步机械臂位姿')
            _,xyz,rot = nearest
        elif not self.enabled:
            return self.drop('等待确认相机观测姿态')
        try:
            if isinstance(rows, Measurements):
                origin, rotation = s.engine.project_batch(t, rows, xyz, rot)
                projected = rows
            else:
                projected, origin, rotation = s.engine.project_frame(t, rows, xyz, rot)
        except IndexError:
            return self.drop('缺少对应时刻的位姿')
        self.last_frame = t
        self.frames += 1
        self.reason = ''
        if doc is None and self.sim:
            from .simulation import SIM_INTRINSICS
            doc = dict(intrinsics=SIM_INTRINSICS, objects=[dict(centroid=r[1:4]) for r in rows],
                       status='ok')
        self.view_polygon = []
        visible = None
        if doc is not None:
            # Memory inspects the view synchronously, only for unmatched tracks.
            view = View(origin, rotation, c, doc, lambda: self.aligned_depth(t, doc),
                        self.geometry_cache)
            self.view_polygon = view.polygon
            visible = view.visible
        self.update_map(t, projected, visible)

    def update_map(self, t, projected, visible=None):
        self.memory.update(t, projected, visible)


    def publish(self):
        s = self.session
        now = self.now()
        s.check(now)
        elapsed = time.monotonic()-self.sample
        if elapsed >= 1:
            self.hz,self.fps = round(self.count/elapsed),round(self.frames/elapsed)
            self.count = self.frames = 0
            self.sample = time.monotonic()
        active = s.state=='running'
        pose = s.engine.pose()
        if active:
            msg = self.pose_message
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(round(s.last*1e9), 1_000_000_000)
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z = pose[:3]
            msg.pose.orientation.z = math.sin(pose[3]/2)
            msg.pose.orientation.w = math.cos(pose[3]/2)
            self.pose_pub.publish(msg)
        if s.state=='calibrating' and not s.fresh(now):
            s.message = '等待有效 IMU 数据'
        elif s.state=='calibrating':
            s.message = '等待连续静止'
        objects, counts = self.memory.snapshot(now, active)
        grasp = self.grasp.state(now)
        events = list(self.memory.events)
        view = self.view_polygon if active and now-self.last_frame <= self.memory.gap else []
        common = dict(grasp=grasp, events=events, counts=counts, stamp=now, frame_id='map',
                      mode=self.mode, showcase=bool(self.sim and self.demo.showcase))
        warning = active and now-s.corrected>self.cfg['drift_warn_s'] and not self.sim
        state = dict(busy=bool(self.sim and self.demo.action), state=s.state, source=self.source,
                     start=s.start, view=view, pose=pose, warning=warning,
                     message=self.reason if active and self.reason else s.message,
                     ready=s.ready, hz=self.hz, fps=self.fps,
                     yolo_count=self.yolo_count if now-self.yolo_time<.5 else 0,
                     dropped=self.dropped, trail=list(s.trail)[::max(1,len(s.trail)//300)])
        summary = dict(valid=active, drift_warning=warning)
        feedback = dict(grasp, stamp=now, mode=self.mode)
        try:
            grasp_text = self.writer.encode(feedback)
            state_text, object_text = self.writer.packets(common, state, summary, objects)
        except (TypeError, ValueError, OverflowError):
            # Retain the standard encoder for exceptional scalar types.
            grasp_text = json.dumps(feedback, ensure_ascii=False)
            state_text = json.dumps(dict(common, **state, objects=objects))
            confirmed = [o for o in objects if o['confirmed']]
            object_text = json.dumps(dict(common, **summary, objects=confirmed))
        self.grasp_pub.publish(String(data=grasp_text))
        self.status.publish(String(data=state_text))
        self.objects.publish(String(data=object_text))


def main():
    rclpy.init()
    node = Mapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
