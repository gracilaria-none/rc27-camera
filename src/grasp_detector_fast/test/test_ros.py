"""Exercise message synchronization, actual image decoding and output expiry."""

import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from std_msgs.msg import Bool

from grasp_detector_fast.detector import Detector
from grasp_detector_fast.sim_camera import make_frame


@pytest.fixture
def detector(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=['--ros-args', '-r', '__ns:=/grasp_test'])
    node = Detector()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def pair(node, delay=0.0, float_depth=False):
    bgr, z, _ = make_frame('mixed', 1.5, 160, 120)
    rgb = node.bridge.cv2_to_imgmsg(bgr[:, :, ::-1].copy(), 'rgb8')
    if float_depth:
        depth = node.bridge.cv2_to_imgmsg(z.astype(np.float32) / 1000., '32FC1')
    else:
        depth = node.bridge.cv2_to_imgmsg(z, '16UC1')
    now = node.get_clock().now()
    rgb.header.stamp = now.to_msg()
    depth.header.stamp = (now + Duration(seconds=delay)).to_msg()
    return rgb, depth


def send(node, *frames):
    node.rgb_sub.signalMessage(frames[0])
    node.depth_sub.signalMessage(frames[1])


@pytest.mark.parametrize('meters', [True, False])
def test_sync_and_watchdog(detector, meters):
    node = detector
    old = pair(node)
    node.on_lift(Bool(data=True))
    send(node, *old)
    assert len(node.tracker.history) == 0
    for _ in range(5):
        send(node, *pair(node, delay=.01, float_depth=meters))
    assert node.last_status == 'GRASPED'
    assert node.tracker.held.color == 'RED_BLUE'
    assert node.tracker.held.distance_m == pytest.approx(.16)
    node.last_received -= node.timeout + .1
    node.check_timeout()
    assert not node.lifted and node.last_status == 'UNKNOWN'
    for _ in range(6):
        send(node, *pair(node))
    assert node.last_status == 'UNKNOWN'


def test_unsynced_and_duplicate_images(detector):
    node = detector
    node.on_lift(Bool(data=True))
    send(node, *pair(node, delay=.25))
    assert not node.tracker.history
    frames = pair(node)
    for _ in range(8):
        send(node, *frames)
    assert len(node.tracker.history) == 1 and node.last_status == 'UNKNOWN'


def test_bad_depth_message(detector):
    node = detector
    node.on_lift(Bool(data=True))
    for _ in range(5):
        send(node, *pair(node))
    assert node.last_status == 'GRASPED'
    rgb, depth = pair(node)
    depth.encoding = 'mono8'
    send(node, rgb, depth)
    assert node.last_status == 'UNKNOWN' and not node.tracker.history
    for _ in range(5):
        send(node, *pair(node))
    assert node.last_status == 'GRASPED'


def test_scenario_change_rejection_and_replay(detector):
    from rclpy.parameter import Parameter
    from grasp_detector_fast.sim_camera import SimCamera

    camera = SimCamera()
    try:
        def select(value):
            return camera.set_parameters_atomically([Parameter('scenario', value=value)])

        assert select('mixed').successful
        camera.tick()
        started = camera.start
        assert camera.active == 'mixed'
        assert not select('invalid').successful
        assert camera.mode == camera.active == 'mixed' and camera.start == started
        assert select('mixed').successful
        assert camera.active is None and camera.start > started
        assert select('drop').successful
        assert camera.mode == camera.get_parameter('scenario').value == 'drop'
    finally:
        camera.destroy_node()


def test_camera_depth_units():
    from grasp_detector_fast.detector import calibrated_depth
    raw = np.array([[0, 320, 65535]], dtype=np.uint16)
    assert calibrated_depth(raw, 0.) is raw
    assert calibrated_depth(raw, .001) is raw
    metres = calibrated_depth(raw, .0005)
    assert metres.dtype == np.float32 and metres[0, 1] == pytest.approx(.16)
    assert metres[0, 0] == 0 and np.isnan(metres[0, 2])
    assert raw[0, 2] == 65535
    assert calibrated_depth(metres, 1.) is metres
    assert calibrated_depth(metres, 0.) is metres


def test_camera_topic_defaults(detector):
    assert detector.get_parameter('color_topic').value == '/camera/camera/color/image_raw'
    assert detector.get_parameter('depth_topic').value == '/camera/camera/aligned_depth_to_color/image_raw'
    assert not detector.get_parameter('reliable_input').value
