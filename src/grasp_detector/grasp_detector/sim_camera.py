"""Synthetic camera streams and simulated lift-complete signal for bench testing."""

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

SCENARIOS = ('red', 'blue', 'mixed', 'miss', 'drop', 'invalid_depth',
             'wrong_color', 'far_color', 'unstable', 'contact')
CHOICES = ('cycle',) + SCENARIOS


def make_frame(scenario, elapsed, width=640, height=480):
    """A pick begins in contact. The simulated test lift finishes at t=1 s."""
    if scenario not in SCENARIOS:
        raise ValueError(f'Unknown scenario {scenario}')
    lifted = elapsed >= 1.0 and scenario != 'contact'
    lost = scenario == 'drop' and elapsed >= 2.5
    far = (lifted and scenario in ('miss', 'far_color')) or lost
    bgr = np.full((height, width, 3), [20, 28, 220], np.uint8)
    if scenario == 'blue':
        bgr[:] = (210, 45, 20)
    if scenario in ('mixed', 'drop'):
        # A diagonal boundary tests the classifier without assuming left/right halves.
        yy, xx = np.ogrid[:height, :width]
        bgr[xx < width / 2 + (yy - height / 2) * 0.45] = (210, 45, 20)
    if scenario == 'wrong_color':
        bgr[:] = (30, 180, 45)
    if far and scenario != 'far_color':
        bgr[:] = (125, 122, 120)
        bgr[::36, :] = (85, 82, 80)
        bgr[:, ::36] = (85, 82, 80)
    mm = 720 if far else 160
    if scenario == 'invalid_depth':
        mm = 0
    if scenario == 'unstable':
        mm = 125 if int(elapsed * 10) % 2 else 205
    return bgr, np.full((height, width), mm, np.uint16), lifted


class SimCamera(Node):
    def __init__(self):
        super().__init__('sim_camera')
        self.mode = self.declare_parameter('scenario', 'cycle').value
        if self.mode not in CHOICES:
            raise ValueError(f'scenario must be one of {CHOICES}')
        self.bridge = CvBridge()
        self.color = self.create_publisher(Image, 'sim_camera/color', 2)
        self.depth = self.create_publisher(Image, 'sim_camera/depth', 2)
        self.lift = self.create_publisher(Bool, 'sim_camera/lifted', 2)
        self.start = self.get_clock().now()
        self.active = None
        self.add_on_set_parameters_callback(self.set_scenario)
        self.timer = self.create_timer(1.0 / 15, self.tick)

    def set_scenario(self, parameters):
        # Humble has no post-set hook. Validate the full batch before restarting.
        for p in parameters:
            if p.name == 'scenario' and p.value not in CHOICES:
                return SetParametersResult(successful=False, reason=f'Choose from {CHOICES}')
        for p in parameters:
            if p.name == 'scenario':
                self.mode = p.value
                self.start = self.get_clock().now()
                self.active = None
        return SetParametersResult(successful=True)

    def tick(self):
        now = self.get_clock().now()
        elapsed = (now - self.start).nanoseconds / 1e9
        scenario = self.mode
        if scenario == 'cycle':
            scenario = SCENARIOS[int(elapsed // 4) % len(SCENARIOS)]
            elapsed %= 4.0
        if self.active != scenario:
            self.get_logger().info(f'Simulation: {scenario}')
            self.active = scenario
        bgr, z, lifted = make_frame(scenario, elapsed)
        self.lift.publish(Bool(data=lifted))
        for pub, mat, encoding in [(self.color, bgr, 'bgr8'), (self.depth, z, '16UC1')]:
            msg = self.bridge.cv2_to_imgmsg(mat, encoding)
            msg.header.stamp = now.to_msg()
            msg.header.frame_id = 'sim_color_optical_frame'
            pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimCamera()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
