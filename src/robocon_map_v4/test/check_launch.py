"""Exercise the four launch modes with synthetic data on a private ROS domain."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from std_msgs.msg import String, Bool, Float64MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
import yaml


def live_targets():
    """Inverse-project known map coordinates into an R1 optical camera."""
    configs = Path(get_package_share_directory('robocon_map_v4')) / 'config'
    field = yaml.safe_load((configs / 'field.yaml').read_text())
    x, y, _, heading = field['starts']['R1']
    a = math.radians(heading)
    sx, sy = field['sites'][0]
    objects, matrix = [], []

    def add(code, px, py, color, stack=None):
        dx, dy = px - x, py - y
        right = dx * math.sin(a) - dy * math.cos(a)
        front = dx * math.cos(a) + dy * math.sin(a) - .2  # mount translation
        obj = dict(centroid=[right, 0., front], confidence=.9, color=color)
        if stack is not None:
            obj['stack'] = stack
        objects.append(obj)
        matrix.extend([float(code), math.hypot(front, right), math.atan2(front, right)])

    add(1, x, y + 1.2, 'red')
    add(20, sx, sy, 'mixed', dict(type='blue-red', layers=['blue', 'red']))
    # The centre lies outside the zone, but 55 mm of the 350 mm base overlaps it.
    add(24, sx + .37, sy, 'red',
        dict(type='red-tower', layers=['red', 'blue'], tower_color='red'))
    return objects, matrix


def check_live(objects, source):
    by_code = {obj['code']: obj for obj in objects}
    cube, stack, tower = (by_code[code] for code in (1, 20, 24))
    assert abs(cube['y'] - 1.55) < .01 and cube['kind'] == 'cube', cube
    assert cube['placement'] == 'outside' and not cube['site'], cube
    assert stack['kind'] == 'stack' and stack['layers'] == ['blue', 'red'], stack
    assert stack['placement'] == 'inside' and stack['site'] == 'L1-01', stack
    assert abs(stack['margin_m'] - .075) < .002, stack
    assert tower['kind'] == 'tower' and tower['layers'][-1] == 'red', tower
    if source == 'detections':
        assert tower['layers'] == ['red', 'blue', 'red'], tower
    assert tower['placement'] == 'overlap' and tower['site'] == 'L1-01', tower
    assert abs(tower['margin_m'] + .295) < .002, tower
    assert all(obj['estimated'] and obj['confirmed'] for obj in objects), objects


def run(mode, source):
    print('Testing', mode, source, flush=True)
    objects, matrix_data = live_targets()
    proc = subprocess.Popen(
        ['ros2', 'launch', 'robocon_map_v4', 'field.launch.py',
         'mode:=' + mode, 'source:=' + source,
         'arm:=dynamic' if mode == 'live' else 'arm:=fixed'],
        start_new_session=True, env=dict(os.environ, QT_QPA_PLATFORM='offscreen'))
    n = rclpy.create_node('field_check_v4')
    try:
        state, published = {}, {}
        n.create_subscription(String, '/robocon_map_v3/state',
                              lambda m: state.update(json.loads(m.data)), 1)
        n.create_subscription(String, '/robocon_map_v3/objects',
                              lambda m: published.update(json.loads(m.data)), 1)
        cmd = n.create_publisher(String, '/robocon_map_v3/command', 10)
        imu = n.create_publisher(Imu, '/imu/data_raw', 10)
        mount = n.create_publisher(TransformStamped, '/robocon_map_v3/camera_mount', 10)
        matrix = n.create_publisher(Float64MultiArray, '/rgbd_cube_and_tower_free/object_matrix', 10)
        det = n.create_publisher(String, '/rgbd_cube_and_tower_free/detections', 10)
        button = n.create_publisher(Bool, '/robocon_map_v3/start', 1)

        def wait(condition, limit=8.):
            end = time.monotonic() + limit
            while not condition():
                assert time.monotonic() < end and proc.poll() is None, (state, published)
                if mode == 'live':
                    m = Imu()
                    m.header.stamp = n.get_clock().now().to_msg()
                    m.orientation.w = 1.
                    m.linear_acceleration.z = -9.81
                    imu.publish(m)
                    tf = TransformStamped()
                    tf.header.stamp = m.header.stamp
                    tf.header.frame_id = 'base_link'
                    tf.child_frame_id = 'camera_link'
                    tf.transform.rotation.w = 1.
                    tf.transform.translation.x = .2
                    mount.publish(tf)
                    if source == 'matrix':
                        matrix.publish(Float64MultiArray(data=matrix_data))
                    else:
                        ts = m.header.stamp
                        det.publish(String(data=json.dumps(dict(
                            stamp=dict(sec=ts.sec, nanosec=ts.nanosec), frame_id='camera_optical',
                            objects=objects))))
                rclpy.spin_once(n, timeout_sec=.01)

        wait(lambda: state.get('ready') and button.get_subscription_count()
             and cmd.get_subscription_count())
        assert state['state'] == 'standby' and not state['objects']
        button.publish(Bool(data=True))
        wait(lambda: state.get('objects') and state['objects'][0]['confirmed'])
        if mode == 'live':
            wait(lambda: len(published.get('objects', [])) == 3
                 and len(state['objects']) == 3 and all(o['confirmed'] for o in state['objects']))
            assert published['valid'] and not state['showcase']
            check_live(state['objects'], source)
            check_live(published['objects'], source)
        else:
            cmd.publish(String(data='forward'))
            wait(lambda: state['pose'][1] > .835 and not state['busy'])
            assert abs(state['pose'][1] - .85) < .03
            cmd.publish(String(data='right'))
            wait(lambda: abs(state['pose'][3] - math.pi / 4) < .0001 and not state['busy'])
            print('pose', state['pose'], 'tracks', len(state['objects']),
                  'Hz', state['hz'], state['fps'], flush=True)
            if source == 'detections':
                assert abs(state['objects'][0]['y'] - 1.75) < .025

            expected = {'inside', 'overlap', 'outside', 'unknown'}
            cmd.publish(String(data='demo'))
            wait(lambda: state.get('showcase')
                 and all(state['counts'].get(k) for k in expected)
                 and {o['placement'] for o in published.get('objects', [])} == expected)
            assert {'cube', 'cap', 'stack', 'tower', 'unknown'} <= {
                o['kind'] for o in published['objects']}, published
            if source == 'detections':
                assert any(o['kind'] == 'tower' and o['code'] == 0
                           for o in published['objects']), published
            for status in expected:
                assert state['counts'][status] == sum(
                    o['confirmed'] and o['placement'] == status for o in state['objects']), state
            cmd.publish(String(data='demo'))
            wait(lambda: not state['showcase'] and any(o['confirmed'] for o in state['objects']))
        cmd.publish(String(data='pause'))
        wait(lambda: state['state'] == 'paused')
        cmd.publish(String(data='select B3'))
        wait(lambda: state['start'] == 'B3')
        cmd.publish(String(data='retry'))
        wait(lambda: state['state'] == 'running' and state['pose'][2] == .6)
        assert state['objects']
        cmd.publish(String(data='reset'))
        wait(lambda: state['state'] == 'standby' and not state['objects']
             and not published.get('objects') and not published.get('valid'))
        assert not state['showcase'] and not any(state['counts'].values())
        print('PASS', mode, source, flush=True)
    finally:
        n.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID', '0') != '0'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    try:
        run('sim', 'detections')
        run('sim', 'matrix')
        run('live', 'matrix')
        run('live', 'detections')
    finally:
        rclpy.try_shutdown()
