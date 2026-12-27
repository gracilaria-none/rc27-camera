"""Exercise installed nodes using only loopback DDS, synthetic images and a PTY."""

from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty

from ament_index_python.packages import get_package_prefix
from imu_map.imu_map import crc8, crc16
import rclpy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray, String


@contextmanager
def running(*command):
    proc = subprocess.Popen(command, start_new_session=True)
    try:
        yield proc
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
                raise


def wait_for(node, processes, condition, description, timeout=15):
    end = time.monotonic() + timeout
    while not condition():
        for proc in processes:
            if proc.poll() is not None:
                raise RuntimeError(f'{proc.args} exited with {proc.returncode}')
        if time.monotonic() >= end:
            raise TimeoutError(description)
        rclpy.spin_once(node, timeout_sec=.02)


def check_grasp(package="grasp_detector"):
    with ExitStack() as stack:
        node = rclpy.create_node('check_grasp')
        stack.callback(node.destroy_node)
        statuses = []
        node.create_subscription(String, '/grasp/status', lambda m: statuses.append(m.data), 10)
        proc = stack.enter_context(running('ros2', 'launch', package, 'grasp.launch.py',
                                           'simulate:=true', 'scenario:=drop'))
        for state in ('GRASPED', 'DROPPED'):
            wait_for(node, [proc], lambda: state in statuses, f'grasp state {state}')
            statuses.clear()
        print(f'PASS {package}: GRASPED -> DROPPED', flush=True)


def packet(kind, payload, sequence):
    header = bytes((0xfc, kind, len(payload), sequence % 256))
    return header + struct.pack('>BH', crc8(header), crc16(payload)) + payload + b'\xfd'


def check_mapping(variant):
    package = 'rgbd_cube_and_tower_' + variant
    with ExitStack() as stack:
        master, slave = pty.openpty()
        stack.callback(os.close, master)
        stack.callback(os.close, slave)
        tty.setraw(slave)
        os.set_blocking(master, False)
        node = rclpy.create_node('check_mapping')
        stack.callback(node.destroy_node)
        state, codes = {}, set()
        imu_count = 0

        def imu(msg):
            nonlocal imu_count
            if (msg.header.frame_id != 'imu_link' or abs(msg.linear_acceleration.z - 9.81) > .001
                    or msg.orientation.w != 1.0 or msg.header.stamp.sec <= 0):
                raise ValueError('Unexpected decoded IMU values')
            imu_count += 1

        def matrix(msg):
            if sorted(msg.data[::3]) != [1., 3., 25.]:
                raise ValueError(f'Unexpected {package} matrix: {msg.data}')
            codes.update(msg.data[::3])

        def send_imu():
            stamp = time.monotonic_ns() // 1000
            acc = struct.pack('<12fq', 0, 0, 0, 0, 0, 9.81, 0, 0, 0, 0, 0, 0, stamp)
            attitude = struct.pack('<10fq', 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, stamp)
            os.write(master, packet(0x40, acc, stamp) + packet(0x41, attitude, stamp+1))

        node.create_subscription(Imu, '/imu/data_raw', imu, 10)
        node.create_subscription(Float64MultiArray, f'/{package}/object_matrix', matrix, 10)
        node.create_subscription(String, '/robocon_map/state', lambda m: state.update(json.loads(m.data)), 10)
        start = node.create_publisher(Bool, '/robocon_map/start', 1)
        ready = node.create_publisher(Bool, '/robocon_map/camera_ready', 1)
        driver = Path(get_package_prefix('imu_map')) / 'lib/imu_map/imu_map'
        mapper = Path(get_package_prefix('robocon_map')) / 'lib/robocon_map/mapper'
        procs = [
            stack.enter_context(running(driver, '--ros-args', '-p', 'port:=' + os.ttyname(slave))),
            stack.enter_context(running(mapper, '--ros-args', '-p', 'mode:=live', '-p', 'start:=R2',
                                        '-r', f'/rgbd_cube_and_tower_free/detections:=/{package}/detections')),
            stack.enter_context(running('ros2', 'launch', package, 'cube_and_tower.launch.py',
                                        'source:=synthetic', 'dashboard:=false')),
        ]
        wait_for(node, procs, lambda: node.count_publishers('/imu/data_raw'), 'IMU driver startup')
        timer = node.create_timer(.01, send_imu)
        wait_for(node, procs, lambda: state.get('ready') and imu_count > 50 and codes and
                 start.get_subscription_count() and ready.get_subscription_count(),
                 f'{package}: waiting for IMU calibration and detections', 45)
        ready.publish(Bool(data=True))
        start.publish(Bool(data=True))
        wait_for(node, procs, lambda: state['state'] == 'running' and {1, 3, 25}.issubset(
            obj['code'] for obj in state['objects'] if obj['confirmed']), f'{package}: map tracks')
        timer.cancel()
        wait_for(node, procs, lambda: state['state'] == 'lost', 'IMU loss handling', 3)
        print(f'PASS {variant}: PTY -> {imu_count} IMU messages, confirmed 1/3/25, IMU loss -> lost',
              flush=True)


if __name__ == '__main__':
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise SystemExit('Use scripts/test.sh integration with a dedicated nonzero ROS_DOMAIN_ID')
    rclpy.init()
    try:
        check_grasp()
        check_grasp("grasp_detector_fast")
        for name in ('free', 'rt'):
            check_mapping(name)
    finally:
        rclpy.try_shutdown()
