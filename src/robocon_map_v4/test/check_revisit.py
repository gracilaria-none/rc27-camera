"""Exercise the live ROS interface using local synthetic camera and IMU messages."""
import json
import os
import signal
import subprocess
import time
from array import array

from geometry_msgs.msg import PointStamped
import rclpy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, Int32, String


def run():
    assert os.environ.get('ROS_DOMAIN_ID', '0') != '0'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    proc = subprocess.Popen(['ros2', 'launch', 'robocon_map_v4', 'field.launch.py',
                             'mode:=live', 'gui:=false'], start_new_session=True)
    node = rclpy.create_node('revisit_check')
    ns = '/robocon_map_v3/'
    state, objects, grasp = {}, {}, {}

    def listen(topic, data):
        node.create_subscription(String, ns+topic, lambda m: data.update(json.loads(m.data)), 10)

    listen('state', state)
    listen('objects', objects)
    listen('grasp_state', grasp)
    imu = node.create_publisher(Imu, '/imu/data_raw', 10)
    rgbd = node.create_publisher(String, '/rgbd_cube_and_tower_free/detections', 10)
    depth = node.create_publisher(Image, '/camera/camera/aligned_depth_to_color/image_raw', 10)
    ready = node.create_publisher(Bool, ns+'camera_ready', 10)
    start = node.create_publisher(Bool, ns+'start', 10)
    target = node.create_publisher(Int32, ns+'grasp_target', 10)
    point = node.create_publisher(PointStamped, ns+'grasp_point', 10)
    result = node.create_publisher(String, '/grasp/status', 10)
    phase = node.create_publisher(Bool, '/grasp/lifted', 10)
    names = [ready, start, target, point, result, phase, depth, rgbd]
    intr = dict(fx=170., fy=170., cx=119.5, cy=89.5, width=240, height=180)
    cube = dict(centroid=[0., .375, 2.], color='red', confidence=.91)
    tower = dict(centroid=[0., .05, 2.], color='blue', confidence=.91,
                 stack=dict(type='blue-tower', layers=['red', 'blue']))
    pair = dict(centroid=[0., .2, 2.], color='mixed', confidence=.91,
                stack=dict(type='red-blue', layers=['red', 'blue']))
    image = Image(width=240, height=180, step=480, encoding='16UC1')
    frames = {mm: array('B', int(mm).to_bytes(2, 'little')*(240*180))
              for mm in [0, 1000, 1800, 2800]}
    last_imu = last_camera = -1.
    camera = None
    depth_mm = 1800
    status = ''

    def wait(condition, timeout=5.):
        nonlocal last_imu, last_camera
        end = time.monotonic()+timeout
        while not condition():
            now = time.monotonic()
            assert now < end and proc.poll() is None, (state, objects, grasp)
            if now-last_imu > .009:
                m = Imu()
                m.header.stamp = node.get_clock().now().to_msg()
                m.orientation.w = 1.
                m.linear_acceleration.z = 9.81
                imu.publish(m)
                last_imu = now
                if now-last_camera >= .05:
                    last_camera = now
                    if status:
                        result.publish(String(data=status))
                    if camera is not None:
                        image.header.stamp = ts = m.header.stamp
                        image.header.frame_id = 'optical'
                        image.data = frames[depth_mm]
                        depth.publish(image)
                        doc = dict(stamp=dict(sec=ts.sec, nanosec=ts.nanosec),
                                   intrinsics=intr, frame_id='optical', status='ok', objects=camera)
                        rgbd.publish(String(data=json.dumps(doc)))
            rclpy.spin_once(node, timeout_sec=.002)

    def sustain(duration):
        end = time.monotonic()+duration
        wait(lambda: time.monotonic() >= end)

    def obj():
        return (objects.get('objects') or [{}])[0]

    try:
        wait(lambda: state.get('ready') and all(p.get_subscription_count() for p in names), 9.)
        ready.publish(Bool(data=True))
        start.publish(Bool(data=True))
        camera = [tower]
        wait(lambda: obj().get('code') == 25 and state.get('view'))
        ident = obj()['id']
        target.publish(Int32(data=ident))
        wait(lambda: grasp.get('target_id') == ident)
        status = 'NOT_GRASPED'
        wait(lambda: grasp['status'] == status)
        assert obj()['kind'] == 'tower'
        camera = None
        status = 'GRASPED'
        wait(lambda: grasp.get('held') and obj()['kind'] == 'stack')
        assert obj()['layers'] == ['red', 'blue'] and obj()['id'] == ident
        camera = [pair]
        sustain(1.05)
        assert obj()['kind'] == 'stack' and sum(
            e['action'] == 'picked' for e in objects['events']) == 1
        status = 'UNKNOWN'
        wait(lambda: grasp['status'] == status)
        status = 'NOT_GRASPED'
        wait(lambda: grasp['status'] == status and '冲突' in grasp['message'])
        assert not grasp['drop_pending'] and not grasp['held'] and obj()['kind'] == 'stack'
        status = 'GRASPED'
        wait(lambda: grasp['held'])
        assert sum(e['action'] == 'picked' for e in objects['events']) == 1
        status = 'DROPPED'
        wait(lambda: grasp.get('drop_pending') and not grasp['held'])
        assert len(objects['objects']) == 1
        print('PASS live feedback: miss, repeated success, top layer only, drop', flush=True)

        status = 'UNKNOWN'
        phase.publish(Bool(data=False))
        wait(lambda: not grasp.get('target_id') and not grasp['drop_pending'])
        camera = [cube]
        wait(lambda: obj().get('code') == 1)
        camera = [dict(cube, color='blue')]
        wait(lambda: obj().get('code') == 2)
        assert obj()['id'] == ident and len(objects['objects']) == 1
        camera = []
        for depth_mm in (1000, 0, 1800):
            sustain(.55)
            assert obj()['id'] == ident and state['view']
        print('PASS revisit: same ID, color/shape change, occlusion and invalid depth', flush=True)
        depth_mm = 2800
        wait(lambda: not objects['objects'])
        assert objects['events'][-1]['action'] == 'removed'
        depth_mm = 1800
        camera = [cube]
        wait(lambda: obj().get('current'))
        assert obj()['id'] != ident
        p = PointStamped()
        p.header.stamp = node.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        p.point.x, p.point.y = obj()['x'], obj()['y']
        point.publish(p)
        wait(lambda: grasp['target_id'] == obj()['id'])
        phase.publish(Bool(data=True))
        camera = None
        status = 'GRASPED'
        wait(lambda: not objects['objects'] and grasp['held'])
        status = ''
        wait(lambda: not grasp['held'] and grasp['status'] == 'UNKNOWN')
        print('PASS clear view, reappearance, point match, single pick and timeout', flush=True)
    finally:
        node.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)


if __name__ == '__main__':
    rclpy.init()
    try:
        run()
    finally:
        rclpy.try_shutdown()
