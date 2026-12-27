"""Replay ROS messages through the *installed* mapper and optional Qt event loop.

One process per version/case. The sinks capture full messages before DDS, so
neither discovery delays nor simulated wall-clock sleeps count as computation.
"""
import argparse
from array import array
import gc
from importlib import import_module
import json
import math
import os
from pathlib import Path
from statistics import median
import time

import rclpy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String

CASES = {'vga': (640, 480, 4), 'hd': (1280, 720, 4),
         'busy': (1280, 720, 16), 'json': (0, 0, 4),
         'motion': (1280, 720, 4), 'steady': (640, 480, 4)}


class Sink:
    def __init__(self):
        self.count = 0

    def publish(self, msg):
        self.msg = msg
        self.count += 1


def stamp(tick):
    return divmod(tick*10_000_000, 1_000_000_000)


def stream(case, size):
    w, h, count = CASES[case]
    # Same 12-frame ring as the mapper. Half-wave sub-centimetre motion,
    # intermittent misses, periodic color changes, a foreground and a depth hole.
    images = []
    for i in range(12 if w else 0):
        msg = Image(width=w, height=h, step=w*2, encoding='16UC1')
        msg.header.frame_id = 'optical'
        msg.data = array('B', (0 if i == 0 else 1100 if i == 1 else 2900).to_bytes(2, 'little'))*(w*h)
        images.append(msg)
    w, h = w or 640, h or 480
    intr = dict(width=w, height=h, fx=w*.625, fy=w*.625, cx=(w-1)/2, cy=(h-1)/2)
    for i in range(size):
        samples = []
        for tick in range(101+i*5, 106+i*5):
            imu = Imu()
            imu.header.stamp.sec, imu.header.stamp.nanosec = stamp(tick)
            imu.orientation.w, imu.linear_acceleration.z = 1., 9.81
            if case == 'motion':
                angle = .12*math.sin(tick*.018)
                imu.orientation.z, imu.orientation.w = math.sin(angle/2), math.cos(angle/2)
                imu.angular_velocity.z = .216*math.cos(tick*.018)
                imu.linear_acceleration.x = .08*math.sin(tick*.02)
            samples.append(imu)
        sec, ns = stamp(tick)
        objects = []
        for j in range(count):
            if case != 'steady' and j == 1 and i % 24 in (0, 1, 2):
                continue
            x = (j%4 - 1.5)*.43 + (0. if case == "steady" else math.sin((i+j)*.13)*.002)
            z = 1.48 + .42*(j//4)
            obj = dict(centroid=[x, .04 if j%4==3 else .2, z], confidence=.94,
                       color=('red' if (j+(0 if case=='steady' else i//36))%2 else 'blue'))
            if j%4 == 3:
                obj['stack'] = dict(type='red-tower', layers=['blue', 'red'])
            elif j%4 == 2:
                obj['stack'] = dict(type='blue-red', layers=['blue', 'red'])
            objects.append(obj)
        doc = dict(stamp=dict(sec=sec, nanosec=ns), frame_id='optical', intrinsics=intr,
                   status='ok', objects=objects)
        yield samples, images[i%12] if images else None, String(data=json.dumps(doc)), tick/100.


def replay(version, case, frames, gui=False, trace=None):
    module = 'robocon_map_'+version
    Mapper = import_module(module+'.mapper').Mapper
    if gui:
        from PyQt5.QtWidgets import QApplication
        from rclpy.node import Node
        app = QApplication([])
        dashboard = import_module(module+'.dashboard').Dashboard
        station = Node('replay_dashboard')
        ui = dashboard(station)
        ui.timer.stop()
        ui.resize(1390, 940)
        ui.show()
        app.processEvents()
    m = Mapper()
    m.enabled = True
    m.status, m.objects, m.grasp_pub, m.pose_pub = Sink(), Sink(), Sink(), Sink()
    for i in range(101):
        m.session.imu(i/100., [0.,0.,0.,1.], [0.,0.,9.81], [0.,0.,0.])
    m.session.command('start', 1.)
    assert m.mode == 'live' and m.session.state == 'running'
    warm = 40
    data = list(stream(case, frames+warm))
    recorded = []
    times = []
    m.now = lambda: clock
    # Avoid variations caused by real-time FPS counter updates during offline playback.
    m.sample = time.monotonic()+3600
    for i, (imus, image, msg, clock) in enumerate(data):
        if image is not None:
            image.header.stamp = imus[-1].header.stamp
        if i == warm:
            gc.collect()
            cpu = time.process_time_ns()
        start = time.perf_counter_ns()
        for imu in imus:
            m.imu(imu)
        t1 = time.perf_counter_ns()
        if image is not None:
            m.depth(image)
        m.detections(msg)
        t2 = time.perf_counter_ns()
        if i % 2:
            m.publish()
        t3 = time.perf_counter_ns()
        if gui and i % 2:
            ui.receive(m.status.msg)
            app.processEvents()
        end = time.perf_counter_ns()
        if i >= warm:
            times.append((t1-start, t2-t1, t3-t2, end-t3, t3-start, end-start))
        if trace is not None and i%2:
            pose = m.pose_pub.msg
            recorded.append([json.loads(p.msg.data) for p in (m.status, m.objects, m.grasp_pub)]+[
                [pose.header.stamp.sec, pose.header.stamp.nanosec, pose.pose.position.x,
                 pose.pose.position.y, pose.pose.position.z, pose.pose.orientation.z, pose.pose.orientation.w]])
    cpu = (time.process_time_ns()-cpu)/frames/1000
    assert m.frames == len(data) and not m.dropped and not m.pending_frames
    assert all(s.count == len(data)//2 for s in (m.status, m.objects, m.grasp_pub, m.pose_pub))
    assert len(json.loads(m.status.msg.data)['objects']) == CASES[case][2]
    if trace is not None:
        Path(trace).write_text(json.dumps(recorded, ensure_ascii=False))
    mem = {line.split(':')[0]: int(line.split()[1]) for line in
           Path('/proc/self/status').read_text().splitlines() if line.startswith(('VmRSS:', 'VmHWM:'))}
    result = dict(mean_us=round(sum(row[-1] for row in times)/frames/1000, 3),
                  version=version, case=case, gui=gui, frames=frames, cpu_us=round(cpu, 2),
                  peak_rss_kib=mem['VmHWM'], rss_kib=mem['VmRSS'])
    for name, arr in zip(('imu','camera','publish','gui','mapper','total'), zip(*times)):
        # Each sample covers two camera frames and one publication.
        pairs = [(a+b)/2000 for a,b in zip(arr[::2],arr[1::2])]
        result[name+'_us'] = round(median(pairs), 2)
        if name in ('mapper', 'total'):
            result[name+'_p95_us'] = round(sorted(pairs)[int(len(pairs)*.95)], 2)
    if gui:
        ui.close()
        station.destroy_node()
    m.destroy_node()
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('version', choices=['v3', 'v4'])
    parser.add_argument('case', choices=CASES)
    parser.add_argument('--frames', type=int, default=400)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--trace')
    args = parser.parse_args()
    if (args.frames <= 0 or args.frames%2 or os.getenv('ROS_LOCALHOST_ONLY') != '1'
            or int(os.getenv('ROS_DOMAIN_ID','0')) == 0):
        parser.error('Use an even positive frame count and a private nonzero LOCALHOST ROS domain')
    rclpy.init(args=['--ros-args','-p','mode:=live'])
    try:
        print(json.dumps(replay(**vars(args))))
    finally:
        rclpy.try_shutdown()
