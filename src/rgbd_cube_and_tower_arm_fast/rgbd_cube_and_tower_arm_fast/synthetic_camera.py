"""无相机演示源。预先生成环形轨迹，定时器只负责加时间戳和发布。"""

import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool

from .camera import Camera
from .config import load
from .synthetic import base_pose, render, scene


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__('rgbd_cube_and_tower_arm_synthetic_camera')
        cfg = load(self.declare_parameter('config_file', '').value)
        fps = self.declare_parameter('fps', 30.0).value
        self.pose_pub = self.create_publisher(
            TransformStamped, '/rgbd_cube_and_tower_arm/sim/camera_transform', 1)
        self.info_pub = self.create_publisher(CameraInfo, cfg['camera_info_topic'], 1)
        self.color_pub = self.create_publisher(Image, cfg['color_topic'], 1)
        self.depth_pub = self.create_publisher(Image, cfg['depth_topic'], 1)
        camera = Camera()
        self.info = CameraInfo(width=camera.width, height=camera.height)
        self.info.k = [camera.fx, 0., camera.cx, 0., camera.fy, camera.cy, 0., 0., 1.]
        self.info.header.frame_id = 'synthetic_color_optical_frame'
        bridge = CvBridge()
        boxes = scene('red', -0.52) + scene('blue-tower') + scene('mixed', 0.5)
        self.frames = []
        for i in range(60):
            phase = math.tau*i/60
            rotation, eye = base_pose(phase)
            pose = TransformStamped(child_frame_id=self.info.header.frame_id)
            pose.header.frame_id = 'sim_base'
            t, q = pose.transform.translation, pose.transform.rotation
            t.x, t.y, t.z = map(float, eye)
            vector = cv2.Rodrigues(rotation)[0].ravel()
            half = np.linalg.norm(vector) / 2
            q.x, q.y, q.z = map(float, vector * (0.5 * np.sinc(half / math.pi)))
            q.w = math.cos(half)
            rgb, z = render(boxes, phase=phase, noise_mm=2, holes=0.01, seed=i)
            raw = np.rint(z / (cfg['depth_scale'] or 0.001)).astype(np.uint16)
            self.frames.append((bridge.cv2_to_imgmsg(rgb, 'rgb8'), bridge.cv2_to_imgmsg(raw, '16UC1'), pose))
        self.lift_pub = None
        if self.declare_parameter('grasp_demo', False).value:
            # The wrist-held block occludes the distant scene on BOTH inputs.
            # Only the synthetic camera publishes frames and simulated lift.
            self.lift_pub = self.create_publisher(Bool, '/rgbd_cube_and_tower_arm/sim/lifted', 1)
            near = np.empty((camera.height, camera.width, 3), dtype=np.uint8)
            near[:, :camera.width//2] = (210, 38, 20)
            near[:, camera.width//2:] = (25, 45, 220)
            value = round(.16 / (cfg['depth_scale'] or .001))
            if not 0 < value < 65535:
                raise ValueError('depth_scale 无法用 16UC1 表示 0.16 米的模拟深度')
            raw = np.full(near.shape[:2], value, np.uint16)
            self.contact = (bridge.cv2_to_imgmsg(near, 'rgb8'), bridge.cv2_to_imgmsg(raw, '16UC1'))
        self.index = 0
        if self.lift_pub is None:
            self.create_timer(1/fps, self._publish)
        else:
            self.lift_tick = True
            self.create_timer(.5/fps, self._step)
        self.get_logger().info(f'合成相机已就绪，640×480 @ {fps:g} Hz')

    def _step(self):
        # Deliver the lift between exposures. The original detector rejects
        # frames stamped before receipt of a change in the lift signal.
        if self.lift_tick:
            self.lift_pub.publish(Bool(data=50 <= self.index < 95))
        else:
            self._publish()
        self.lift_tick = not self.lift_tick

    def _publish(self):
        period = len(self.frames)
        color, depth, pose = self.frames[self.index % period]
        if self.lift_pub is not None:
            # Two camera orbits per pick. Contact precedes the test lift.
            # On loss the original view returns while the lift stays high.
            period *= 2
            if 45 <= self.index < 65:
                color, depth = self.contact
        self.info.header.stamp = self.get_clock().now().to_msg()
        color.header = depth.header = self.info.header
        pose.header.stamp = self.info.header.stamp
        self.pose_pub.publish(pose)
        self.info_pub.publish(self.info)
        self.color_pub.publish(color)
        self.depth_pub.publish(depth)
        self.index = (self.index + 1) % period


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SyntheticCamera()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
