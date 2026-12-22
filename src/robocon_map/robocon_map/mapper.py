from collections import deque
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import String, Bool, Float64MultiArray
import yaml

from .inputs import json_rows, matrix_rows, stamp
from .session import Session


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
        super().__init__('robocon_map')
        directory = Path(get_package_share_directory('robocon_map'))/'config'
        param = lambda k,v: self.declare_parameter(k,v).value
        self.cfg = c = config(param('config',str(directory/'system.yaml')))
        field = config(param('field',str(directory/'field.yaml')))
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
        self.status = self.create_publisher(String,'~/state',1)
        self.objects = self.create_publisher(String,'~/objects',1)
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

    def control(self,cmd):
        s = self.session
        before = s.epoch
        s.command(cmd,self.now())
        if s.epoch != before:
            self.last_frame = self.last_fix = -1e10
            self.tx.clear()
            self.reason = ''
        if self.sim:
            self.demo.control(cmd)

    def enable(self,msg):
        self.enabled = msg.data

    def stop(self,msg):
        self.session.stop_until = self.now()+.15 if msg.data else -1e10

    def imu(self,msg):
        q = msg.orientation
        if msg.orientation_covariance[0] == -1 or msg.linear_acceleration_covariance[0] == -1:
            return
        t = stamp(msg.header)
        if abs(self.now()-t) > self.cfg['max_gap']:
            return
        self.session.imu(t,[q.x,q.y,q.z,q.w],vec(msg.linear_acceleration),vec(msg.angular_velocity))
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
            self.last_fix = s.corrected = t
            self.reason = ''
        except (IndexError,ValueError):
            self.drop('校正时间或姿态无效')

    def drop(self,reason):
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
            self.observe(*json_rows(msg.data,self.cfg))
        except (KeyError,ValueError,TypeError,AttributeError,OverflowError):
            self.drop('检测格式或相机坐标系无效')

    def matrix(self,msg):
        try:
            self.observe(self.session.last,matrix_rows(msg.data,self.cfg))
        except (ValueError,TypeError):
            self.drop('矩阵格式无效')

    def observe(self,t,rows):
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
            projected = s.engine.project(t,rows,xyz,rot)
        except IndexError:
            return self.drop('缺少对应时刻的位姿')
        self.last_frame = t
        self.frames += 1
        self.reason = ''
        s.engine.update(t,projected)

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
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = rclpy.time.Time(nanoseconds=round(s.last*1e9)).to_msg()
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z = pose[:3]
            msg.pose.orientation.z = math.sin(pose[3]/2)
            msg.pose.orientation.w = math.cos(pose[3]/2)
            self.pose_pub.publish(msg)
        if s.state=='calibrating' and not s.fresh(now):
            s.message = '等待有效 IMU 数据'
        elif s.state=='calibrating':
            s.message = '等待连续静止'
        rows = s.engine.objects(now)
        objects = [dict(zip(('id','code','x','y','z','confidence','age','hits','confirmed'),r))
                   for r in rows]
        for o in objects:
            for key in ('id','code','hits'):
                o[key] = int(o[key])
            o['confirmed'] = bool(o['confirmed'])
        data = dict(busy=bool(self.sim and self.demo.action),state=s.state,mode=self.mode,source=self.source,start=s.start,
                    pose=pose,stamp=now,frame_id='map',objects=objects,
                    warning=active and now-s.corrected>self.cfg['drift_warn_s'] and not self.sim,
                    message=(self.reason if active and self.reason else s.message),ready=s.ready,hz=self.hz,fps=self.fps,
                    yolo_count=self.yolo_count if now-self.yolo_time<.5 else 0,
                    dropped=self.dropped,trail=list(s.trail)[::max(1,len(s.trail)//300)])
        self.status.publish(String(data=json.dumps(data,separators=(',',':'))))
        self.objects.publish(String(data=json.dumps(dict(stamp=now,frame_id='map',
            mode=self.mode,valid=active,drift_warning=data['warning'],objects=[o for o in objects if o['confirmed']]))))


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
