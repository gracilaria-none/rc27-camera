"""Check shared RGB-D inputs, output timestamps and lift handling on an isolated ROS domain."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

ARM = 'rgbd_cube_and_tower_arm'
GRASP = 'grasp_detector'
SIM = f'/{ARM}/sim/'
SENSOR = '/camera/camera/'


@contextmanager
def launched(source):
    # Humble's launcher can return success even if a child died during SIGINT.
    with TemporaryDirectory() as log_dir:
        with running_nodes(source, log_dir) as session:
            yield session
        logs = list(Path(log_dir).glob('*/launch.log'))
        assert logs and all('[ERROR]' not in log.read_text() for log in logs), source


@contextmanager
def running_nodes(source, log_dir):
    node = rclpy.create_node('check_shared_camera')
    proc = subprocess.Popen(['ros2', 'launch', ARM+'_fast', 'shared_camera.launch.py',
                             'source:='+source, 'dashboard:=false'], start_new_session=True,
                            env=dict(os.environ, ROS_LOG_DIR=log_dir))

    def wait(condition, timeout=15):
        deadline = time.monotonic()+timeout
        while not condition():
            if proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'{source} timed out or exited, nodes={node.get_node_names()}')
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        yield node, wait
    finally:
        node.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
                raise
        if proc.returncode:
            raise RuntimeError(f'{source} launch exited with {proc.returncode}')


def connected(node, topics):
    for name, expected in zip(topics, ([ARM, GRASP], [ARM, GRASP], [ARM])):
        observed = [s.node_name for s in node.get_subscriptions_info_by_topic(name)]
        if sorted(observed) != sorted(expected):
            return False
    return True


def check_publishers(node, topics, camera):
    for name in topics:
        writers = [p.node_name for p in node.get_publishers_info_by_topic(name)]
        if writers != [camera]:
            raise AssertionError((name, writers))
        readers = [s.node_name for s in node.get_subscriptions_info_by_topic(name)]
        print(f'{name}  {camera} -> {readers}', flush=True)
    assert connected(node, topics)
    assert 'sim_camera' not in node.get_node_names()


def stamp_ns(stamp):
    return stamp.sec*10**9 + stamp.nanosec


def external():
    # Emulate an already-running driver with sensor QoS and real topic names.
    from cv_bridge import CvBridge
    topics = [SENSOR+s for s in ('color/image_raw', 'aligned_depth_to_color/image_raw',
                                 'color/camera_info')]
    with launched('external') as (node, wait):
        wait(lambda: connected(node, topics))
        assert all(node.count_publishers(t) == 0 for t in topics)
        assert node.count_publishers('/grasp/lifted') == 0
        pubs = [node.create_publisher(kind, name, qos_profile_sensor_data)
                for kind, name in zip((Image, Image, CameraInfo), topics)]
        lift = node.create_publisher(Bool, '/grasp/lifted', 1)
        wait(lambda: lift.get_subscription_count() and
             all(p.get_subscription_count() == n for p, n in zip(pubs, (2, 2, 1))))
        check_publishers(node, topics, node.get_name())
        states, arm, grasp = [], set(), set()
        node.create_subscription(String, '/grasp/status', lambda msg: states.append(msg.data), 10)
        node.create_subscription(Image, '/grasp/debug_image',
                                 lambda msg: grasp.add(stamp_ns(msg.header.stamp)), 5)

        def detect(msg):
            ts = json.loads(msg.data)['stamp']
            arm.add(ts['sec']*10**9 + ts['nanosec'])

        node.create_subscription(String, f'/{ARM}/detections', detect, 10)
        bridge = CvBridge()
        rgb = bridge.cv2_to_imgmsg(np.full((120, 160, 3), (0, 0, 220), np.uint8), 'bgr8')
        depth = bridge.cv2_to_imgmsg(np.full((120, 160), .16, np.float32), '32FC1')
        info = CameraInfo(width=160, height=120, k=[130., 0., 79.5, 0., 130., 59.5, 0., 0., 1.])

        def send():
            lift.publish(Bool(data=True))
            stamp = node.get_clock().now().to_msg()
            for pub, msg in zip(pubs[::-1], (info, depth, rgb)):
                msg.header.frame_id = 'external_optical'
                msg.header.stamp = stamp
                pub.publish(msg)

        timer = node.create_timer(1/30, send)
        wait(lambda: 'GRASPED' in states and len(arm & grasp) >= 15)
        timer.cancel()
        print('PASS external: one Best Effort camera, 32FC1, both detectors, GRASPED', flush=True)


def synthetic(frames):
    topics = [SIM+k for k in ('color_topic', 'depth_topic', 'camera_info_topic')]
    with launched('synthetic') as (node, wait):
        arm, grasp, states, kinds = {}, {}, [], []
        stats = {}

        def detect(msg):
            doc = json.loads(msg.data)
            ts = doc['stamp']
            stamp = ts['sec']*10**9 + ts['nanosec']
            assert doc['frame_id'] == 'synthetic_color_optical_frame'
            assert doc['stats']['pair_delta_ms'] == 0
            arm[stamp] = node.get_clock().now().nanoseconds
            kinds.append(sorted(o['stack']['type'] or o['color'] for o in doc['objects']))
            stats.update(doc['stats'])

        def debug(msg):
            if msg.header.frame_id:  # Watchdog and lift-only messages carry no camera header.
                assert msg.header.frame_id == 'synthetic_color_optical_frame'
                grasp[stamp_ns(msg.header.stamp)] = node.get_clock().now().nanoseconds

        node.create_subscription(String, f'/{ARM}/detections', detect, 10)
        node.create_subscription(Image, '/grasp/debug_image', debug, 5)
        node.create_subscription(String, '/grasp/status', lambda msg: states.append(msg.data), 10)
        wait(lambda: connected(node, topics) and len(arm) >= 10 and len(grasp) >= 10, 30)
        check_publishers(node, topics+[SIM+'lifted'], ARM+'_synthetic_camera')
        assert node.count_publishers('/grasp/lifted') == 0
        assert [s.node_name for s in node.get_subscriptions_info_by_topic(SIM+'lifted')] == [GRASP]
        start = max(max(arm), max(grasp))
        states.clear()
        kinds.clear()
        wait(lambda: sum(t > start for t in arm) >= frames, frames/15+5)
        end = max(arm)
        wait(lambda: max(grasp) >= end)
        check_publishers(node, topics, ARM+'_synthetic_camera')
        assert ['blue-tower', 'mixed', 'red'] in kinds and [] in kinds
        assert 'GRASPED' in states and 'DROPPED' in states[states.index('GRASPED')+1:], states
        matched = sum(start < t <= end for t in arm.keys() & grasp.keys())
        for name, stream in [('ARM JSON', arm), ('grasp debug image', grasp)]:
            samples = [(t, rx) for t, rx in stream.items() if start < t <= end]
            assert len(samples) >= .95*frames
            hz = (len(samples)-1)*1e9/(samples[-1][1]-samples[0][1])
            latency = [(rx-t)/1e6 for t, rx in samples]
            p50, p95 = np.percentile(latency, [50, 95])
            print(f'{name}: {len(samples)} frames, {hz:.2f} Hz, '
                  f'publish-to-receive P50={p50:.2f} ms P95={p95:.2f} ms', flush=True)
        print(f'Shared stamps: {matched}/{frames}, ARM counters: {stats}', flush=True)
        assert matched >= .95*frames
        print('PASS shared synthetic RGB-D: scene, test lift, GRASPED -> DROPPED', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=180)
    parser.add_argument('--source', choices=['external', 'synthetic', 'both'], default='both')
    args = parser.parse_args()
    if (args.frames < 150 or os.getenv('ROS_LOCALHOST_ONLY') != '1'
            or int(os.getenv('ROS_DOMAIN_ID', '0')) <= 0):
        parser.error('Use >=150 frames, ROS_LOCALHOST_ONLY=1 and a private nonzero ROS_DOMAIN_ID')
    rclpy.init(args=[])
    try:
        if args.source != 'synthetic':
            external()
        if args.source != 'external':
            synthetic(args.frames)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
