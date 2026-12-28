"""ROS 2 adapter for synchronized, registered colour and depth images."""

from dataclasses import asdict
import math
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String

from .debug import draw_debug, window_available
from .tracking import Decision, GraspTracker, TrackingConfig
from .vision import VisionConfig, observe


def read_config(declare, config_class):
    return config_class(**{
        key: declare(key, default).value
        for key, default in asdict(config_class()).items()
    })


def check_image(msg, formats):
    if msg.encoding not in formats:
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')
    if (min(msg.width, msg.height) < 1 or msg.step < msg.width * formats[msg.encoding]
            or msg.step % formats[msg.encoding]
            or len(msg.data) != msg.height * msg.step):
        raise ValueError('Invalid Image dimensions or row stride')


def calibrated_depth(raw, scale):
    """Keep standard ROS encodings zero-copy and honor a shared camera scale."""
    if not scale or scale == (.001 if raw.dtype == np.uint16 else 1.):
        return raw
    metres = np.multiply(raw, scale, dtype=np.float32)
    if raw.dtype == np.uint16:
        metres[raw == 65535] = np.nan
    return metres


class Detector(Node):
    def __init__(self):
        super().__init__('grasp_detector')

        def param(key, default):
            return self.declare_parameter(key, default, ParameterDescriptor(read_only=True))

        self.vision = read_config(param, VisionConfig)
        self.tracker = GraspTracker(read_config(param, TrackingConfig))
        self.bridge = CvBridge()
        rgb = param('color_topic', '/camera/camera/color/image_raw').value
        depth = param('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw').value
        phase = param('lifted_topic', '/grasp/lifted').value
        self.depth_scale = param('depth_scale', 0.0).value
        if not math.isfinite(self.depth_scale) or self.depth_scale < 0:
            raise ValueError('depth_scale must be finite and non-negative')
        reliable = param('reliable_input', False).value
        sensor_qos = (QoSProfile(depth=qos_profile_sensor_data.depth,
                                 reliability=ReliabilityPolicy.RELIABLE)
                      if reliable else qos_profile_sensor_data)
        slop = param('sync_slop_s', 0.04).value
        self.timeout = param('frame_timeout_s', 0.6).value
        if not (math.isfinite(self.timeout) and 0 < slop < self.timeout):
            raise ValueError('Expected 0 < sync_slop_s < frame_timeout_s')
        self.show = param('show_window', False).value
        if self.show and not window_available():
            self.get_logger().warning('Display unavailable. Using debug_image only.')
            self.show = False
        self.lifted = False
        self.gate_ns = 0
        self.last_stamps = (-1, -1)
        self.last_received = None
        self.last_status = None
        self.pubs = {
            name: self.create_publisher(msg_type, 'grasp/' + name, 1)
            for name, msg_type in [
                ('status', String), ('object_type', String), ('distance', Float32),
                ('red_ratio', Float32), ('blue_ratio', Float32), ('reason', String),
                ('debug_image', Image),
            ]
        }
        self.phase_sub = self.create_subscription(Bool, phase, self.on_lift, 10)
        self.rgb_sub = Subscriber(self, Image, rgb, qos_profile=sensor_qos)
        self.depth_sub = Subscriber(self, Image, depth, qos_profile=sensor_qos)
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 8, slop)
        self.sync.registerCallback(self.on_images)
        self.watchdog = self.create_timer(
            min(0.2, self.timeout / 2), self.check_timeout,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Color={rgb} depth={depth} test lift={phase}')

    def on_lift(self, msg):
        if self.lifted != msg.data:
            self.lifted = msg.data
            self.gate_ns = self.get_clock().now().nanoseconds
            self.tracker.reset()
            self.publish(Decision('UNKNOWN', 'confirming' if self.lifted else 'waiting_for_lift'))

    def check_timeout(self):
        if self.last_received is None or time.monotonic() - self.last_received > self.timeout:
            if self.last_received is not None:
                self.tracker.reset()
                self.lifted = False
                self.last_received = None
                self.last_stamps = (-1, -1)
                self.gate_ns = 0
            self.publish(Decision('UNKNOWN', 'no_fresh_frames'))

    def on_images(self, rgb, depth):
        # A pair queued before the test lift must never count toward confirmation.
        now = self.get_clock().now().nanoseconds
        stamps = tuple(Time.from_msg(m.header.stamp).nanoseconds for m in (rgb, depth))
        if (min(stamps) <= 0 or min(stamps) < self.gate_ns
                or max(abs(now - s) for s in stamps) > self.timeout * 1e9
                or any(a <= b for a, b in zip(stamps, self.last_stamps))):
            return
        if self.last_received is not None and time.monotonic() - self.last_received > self.timeout:
            self.check_timeout()
            return
        self.last_stamps = stamps
        self.last_received = time.monotonic()
        try:
            check_image(rgb, {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4})
            check_image(depth, {'16UC1': 2, '32FC1': 4})
            bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
            z = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
            obs = observe(bgr, calibrated_depth(z, self.depth_scale), self.vision)
        except (ValueError, TypeError, CvBridgeError, cv2.error, RuntimeError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.0)
            self.tracker.interrupt()
            self.publish(Decision('UNKNOWN', 'bad_image'))
            return
        decision = self.tracker.update(obs, self.lifted)
        self.publish(decision, obs, bgr, rgb.header)

    def publish(self, decision, obs=None, bgr=None, header=None):
        if decision.status != self.last_status:
            self.get_logger().info(f'{decision.status} ({decision.reason})')
            self.last_status = decision.status
        self.pubs['object_type'].publish(String(data=obs.color if obs else 'UNKNOWN'))
        for topic, attr in [('distance', 'distance_m'), ('red_ratio', 'red_ratio'),
                            ('blue_ratio', 'blue_ratio')]:
            self.pubs[topic].publish(Float32(data=getattr(obs, attr, math.nan)))
        self.pubs['reason'].publish(String(data=decision.reason))
        self.pubs['status'].publish(String(data=decision.status))
        subscribed = self.pubs['debug_image'].get_subscription_count() > 0
        if not self.show and not subscribed:
            return
        image = draw_debug(bgr, obs, decision)
        if subscribed:
            debug = self.bridge.cv2_to_imgmsg(image, 'bgr8')
            if header is not None:
                debug.header = header
            else:
                debug.header.stamp = self.get_clock().now().to_msg()
            self.pubs['debug_image'].publish(debug)
        if self.show:
            cv2.imshow('Grasp detector', image)
            if cv2.waitKey(1) & 0xff in (27, ord('q')):
                self.show = False
                cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        if node.show:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
