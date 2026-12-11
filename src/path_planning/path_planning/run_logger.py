"""run_logger: keeps a record of one run in a folder of its own.

    ros2 run path_planning run_logger      # bringup.launch.py starts it unless record:=false

Into ~/bartender_runs/<date>_<time>/ (the `folder` parameter) it writes:

  events.jsonl  every event the planner and the vision node publish on
                /bartender/events: each job as it starts, each move done or
                failed, what the vision node saw in each image, what
                /find_cups and /refine_cup answered (see run_events.py)
  wrist.csv     where wrist_3_link and the camera lens were in base_link,
                `wrist_rate_hz` times a second while they move, whether
                the gripper was open or closed, and the arm's joint angles
  images/       /vision/debug_image, at most one every `image_period_sec`
                (only published with debug_image:=true)

Every line is on disk as soon as it is written, so the record is whole when
the launch stops everything at the end of a run. Draw a run with

    python3 scripts/plot_run.py ~/bartender_runs/<run>

which needs no ROS. Nothing here can stop a run: a callback that fails logs
a warning and carries on.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from path_planning.run_events import EVENTS_TOPIC, RunRecorder, run_folder

BASE_FRAME = 'base_link'
WRIST_FRAME = 'wrist_3_link'
CAMERA_FRAME = 'camera_color_optical_frame'
DEBUG_IMAGE_TOPIC = '/vision/debug_image'
# As the planner and the vision node publish the events: kept for late joiners
EVENTS_QOS = QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)


def image_to_bgr(msg):
    """Return a BGR uint8 array from a bgr8 or rgb8 sensor_msgs/Image, or None.

    By hand, not with cv_bridge: see vision_node.bgr_to_msg for why.
    """
    if msg.encoding not in ('bgr8', 'rgb8'):
        return None
    rows = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return image[..., ::-1] if msg.encoding == 'rgb8' else image


class RunLogger(Node):
    def __init__(self):
        super().__init__('run_logger')
        self.last_image = 0.0
        self.last_wrist = None
        self.joints = {}  # joint name -> angle, from the last /joint_states
        self.events_seen = 0
        root = self.declare_parameter('folder', '~/bartender_runs').value
        rate = float(self.declare_parameter('wrist_rate_hz', 10.0).value)
        self.image_period = float(self.declare_parameter('image_period_sec', 1.0).value)
        # the wrist is written down only once it has moved this far, m
        self.min_move = float(self.declare_parameter('min_move', 0.002).value)

        try:
            self.folder = run_folder(root)
            self.recorder = RunRecorder(self.folder)
        except OSError as error:
            # the run goes on, unrecorded: the launch stops everything if a node exits
            self.folder, self.recorder = None, None
            self.get_logger().error(f'Cannot record this run in {root}: {error}')
            return

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # the events are latched: those published before this node was up still come
        self.create_subscription(String, EVENTS_TOPIC, self.event_callback, EVENTS_QOS)
        self.create_subscription(Image, DEBUG_IMAGE_TOPIC, self.image_callback, 1)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_timer(1.0 / rate, self.wrist_callback)
        self.create_timer(30.0, self.status_callback)
        self.get_logger().info(f'Recording this run in {self.folder}')

    def event_callback(self, msg):
        try:
            if self.recorder.event(msg.data) is None:
                self.get_logger().warn(f'Not an event, not kept: {msg.data[:80]}')
            else:
                self.events_seen += 1
        except Exception as error:  # a record is never worth stopping the run for
            self.get_logger().warn(f'Could not keep an event: {error}')

    def joint_state_callback(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def wrist_callback(self):
        try:
            wrist = self.tf_buffer.lookup_transform(BASE_FRAME, WRIST_FRAME, Time())
        except TransformException:
            return  # the arm driver is not up yet
        try:
            t, q = wrist.transform.translation, wrist.transform.rotation
            position = (t.x, t.y, t.z)
            if self.last_wrist is not None and max(
                    abs(a - b) for a, b in zip(position, self.last_wrist)) < self.min_move:
                return  # still: no need for a row every tenth of a second
            self.last_wrist = position
            try:
                c = self.tf_buffer.lookup_transform(
                    BASE_FRAME, CAMERA_FRAME, Time()).transform.translation
                camera = (c.x, c.y, c.z)
            except TransformException:
                camera = None
            self.recorder.wrist(time.time(), position, (q.x, q.y, q.z, q.w), camera,
                                self.joints)
        except Exception as error:
            self.get_logger().warn(f'Could not keep the wrist position: {error}')

    def image_callback(self, msg):
        now = time.time()
        if now - self.last_image < self.image_period:
            return
        try:
            image = image_to_bgr(msg)
            if image is None:
                self.get_logger().warn(
                    f'Debug image is {msg.encoding}, not bgr8: not kept',
                    throttle_duration_sec=60.0)
                return
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                self.recorder.image(now, jpeg.tobytes())
                self.last_image = now
        except Exception as error:
            self.get_logger().warn(f'Could not keep a debug image: {error}')

    def status_callback(self):
        self.get_logger().info(
            f'Recorded {self.events_seen} events and {self.recorder.images} images so far '
            f'in {self.folder}')


def main(args=None):
    rclpy.init(args=args)
    node = RunLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.recorder is not None:
            node.recorder.close()
            print(f'Run recorded in {node.folder}. Draw it with: '
                  f'python3 scripts/plot_run.py {node.folder}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
