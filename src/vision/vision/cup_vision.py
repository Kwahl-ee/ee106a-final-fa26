"""Older vision node, kept for bead_level: serves /get_cup_positions.

The launch file runs vision_node instead, which serves the /find_cups and
/refine_cup actions the planner calls. Run this one only on its own, for
bead_level (which asks it for the cup positions). The image code both nodes
use is in detection.py.

The cups all look the same from above (light blue), so each cup is found by
the color of the beads inside it. The cup colors are the fields of
CupPositions.msg (red, green, ...), and a cup "is" the color of its beads.

How it fits with the planner node:
  * The planner moves the wrist camera over a grid of stops. During each stop
    it forwards the RealSense color images, unchanged, on /sweep/image_raw.
  * For every image we look up where the camera was (using the image's own
    header), threshold each bead color in HSV, join the speckles into one
    disc, and measure the disc's middle and size.
  * The size of the disc tells us how high the beads are (see solve_bead_height).
    Then the middle of the disc is cast down onto the plane of the bead
    surface, which gives (x, y) in base_link. The cup's axis is vertical, so
    that is also the middle of the cup's lip.
  * Detections pile up over the sweep. When the planner calls /get_cup_positions
    we merge each object's detections into one position and answer. NaN means
    "not seen", which is what the planner expects. The message is unchanged, so
    the planner does not need to know about bead heights.
  * Bead heights are published separately on /bead_height/<color> (meters above
    the inside floor of the cup) and /fill_fraction/<color> (0 to 1).
"""
import math
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from cup_interfaces.msg import CupPositions
from cup_interfaces.srv import GetCupPositions
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from vision.detection import (DEFAULT_RANGES, bead_disc, best_cluster, clean_mask,
                              largest_whole_blob, raw_mask, solve_bead_height)

# ---------------------------------------------------------------------------
# Names shared with the planner (keep these identical to planner.py)
# ---------------------------------------------------------------------------
BASE_FRAME = 'base_link'
CAMERA_FRAME = 'camera_depth_optical_frame'  # fallback if the image's own frame is not in TF
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'       # from the planner
CUP_SERVICE = '/get_cup_positions'           # we serve this
CLEAR_SERVICE = '/vision/clear_detections'   # optional: forget everything seen so far
DEFAULT_CAMERA_INFO_TOPIC = '/camera/camera/color/camera_info'

COLORS = list(CupPositions.get_fields_and_field_types())


class CupVision(Node):
    def __init__(self):
        super().__init__('cup_vision')

        # These must match the constants at the top of planner.py
        self.table_z = float(self.declare_parameter('table_z', 0.0).value)
        self.cup_height = float(self.declare_parameter('cup_height', 0.10).value)
        self.shaker_height = float(self.declare_parameter('shaker_height', 0.18).value)

        # Inside of the cup, for turning bead disc size into bead height. MEASURE THESE.
        # (inside diameter at the rim, inside diameter at the floor, how high the
        # inside floor is above the table)
        self.d_top = float(self.declare_parameter('cup_inner_top_diameter', 0.085).value)
        self.d_bottom = float(self.declare_parameter('cup_inner_bottom_diameter', 0.055).value)
        self.floor_thickness = float(self.declare_parameter('cup_floor_thickness', 0.01).value)
        # a height estimate this far outside 0..depth is thrown away as a bad measurement
        self.height_margin = float(self.declare_parameter('height_margin', 0.02).value)

        self.min_blob_area = int(self.declare_parameter('min_blob_area', 1500).value)
        self.bead_close_px = int(self.declare_parameter('bead_close_px', 21).value)
        self.bead_open_px = int(self.declare_parameter('bead_open_px', 9).value)
        self.min_observations = int(self.declare_parameter('min_observations', 1).value)
        self.max_rate_hz = float(self.declare_parameter('max_rate_hz', 5.0).value)
        # The planner's Look stops can end a moment before the last image arrives
        self.response_delay = float(self.declare_parameter('response_delay_sec', 0.3).value)
        camera_info_topic = self.declare_parameter(
            'camera_info_topic', DEFAULT_CAMERA_INFO_TOPIC).value
        ranges_file = self.declare_parameter('hsv_ranges_file', '').value

        # Only used if the color camera frame is not in the TF tree and we fall
        # back to the depth camera frame: where the color lens sits in that
        # frame, in meters. Check with:
        #   ros2 run tf2_ros tf2_echo camera_depth_optical_frame camera_color_optical_frame
        self.color_in_depth = np.array(
            self.declare_parameter('color_in_depth_xyz', [0.0, 0.0, 0.0]).value, dtype=float)

        self.depth = self.cup_height - self.floor_thickness  # inside depth of the cup

        self.ranges = dict(DEFAULT_RANGES)
        if ranges_file:
            with open(ranges_file, encoding='utf-8') as f:
                self.ranges.update(yaml.safe_load(f) or {})

        self.names = COLORS + ['shaker']
        for name in self.names:
            if name not in self.ranges:
                self.get_logger().error(f'No HSV range for {name!r}: it will never be found. '
                                        'Add it to the hsv_ranges_file.')

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.detections = {name: [] for name in self.names}  # name -> [(x, y, area, height)]
        self.intrinsics = None  # (fx, fy, cx, cy, width, height)
        self.last_processed = 0.0
        self.warned_fallback = False
        self.images_seen = 0
        self.images_used = 0
        # Publish /vision/debug_image with every detection drawn on it (view it in
        # rqt_image_view). Turn on with: --ros-args -p debug_image:=true
        self.debug_image = bool(self.declare_parameter('debug_image', False).value)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', 1)

        self.height_pubs = {c: self.create_publisher(Float32, f'/bead_height/{c}', 1)
                            for c in COLORS}
        self.fill_pubs = {c: self.create_publisher(Float32, f'/fill_fraction/{c}', 1)
                          for c in COLORS}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        group = ReentrantCallbackGroup()  # so the service can wait while images keep arriving
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback,
                                 qos_profile_sensor_data,
                                 callback_group=group)
        self.create_subscription(Image, SWEEP_IMAGE_TOPIC, self.image_callback, 10,
                                 callback_group=group)
        self.create_service(GetCupPositions, CUP_SERVICE, self.locate_callback,
                            callback_group=group)
        self.create_service(Trigger, CLEAR_SERVICE, self.clear_callback, callback_group=group)

        self.create_timer(5.0, self.status_callback)
        self.get_logger().info(f'Looking for {self.names}, serving {CUP_SERVICE}')

    # -----------------------------------------------------------------------
    # Images in
    # -----------------------------------------------------------------------
    def camera_info_callback(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def image_callback(self, msg):
        self.images_seen += 1
        if time.monotonic() - self.last_processed < 1.0 / self.max_rate_hz:
            return
        if self.intrinsics is None:
            self.get_logger().warn('No camera_info yet, skipping image', throttle_duration_sec=2.0)
            return
        pose = self.camera_pose(msg.header)
        if pose is None:
            return
        self.last_processed = time.monotonic()
        self.images_used += 1

        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        debug = bgr.copy() if self.debug_image else None
        height, width = hsv.shape[:2]

        for name in self.names:
            if name not in self.ranges:
                continue
            mask = raw_mask(hsv, self.ranges[name])

            if name == 'shaker':
                # a solid object: its top is at the shaker's height
                blob = largest_whole_blob(clean_mask(mask), self.min_blob_area)
                if blob is None:
                    continue
                u, v, area = blob
                self.draw(debug, name, u, v, math.sqrt(area / math.pi) * 2.0)
                point = self.pixel_to_base(u, v, width, height,
                                           self.table_z + self.shaker_height, pose)
                bead_height = float('nan')
            else:
                disc = bead_disc(mask, self.bead_close_px, self.bead_open_px, self.min_blob_area)
                if disc is None:
                    continue
                u, v, diameter, area = disc
                self.draw(debug, name, u, v, diameter)
                bead_height = self.estimate_bead_height(u, v, diameter, width, height, pose)
                # Cast onto the bead surface if we know where it is, else onto the lip
                plane_z = (self.table_z + self.floor_thickness + bead_height
                           if not math.isnan(bead_height) else self.table_z + self.cup_height)
                point = self.pixel_to_base(u, v, width, height, plane_z, pose)

            if point is None:
                continue
            with self.lock:
                self.detections[name].append(
                    (float(point[0]), float(point[1]), area, bead_height))

        if debug is not None:
            out = self.bridge.cv2_to_imgmsg(
                cv2.resize(debug, None, fx=0.5, fy=0.5), 'bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)

    @staticmethod
    def draw(image, name, u, v, diameter):
        if image is None:
            return
        cv2.circle(image, (int(u), int(v)), int(diameter / 2), (0, 255, 255), 4)
        cv2.putText(image, name, (int(u) - 40, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                    1.5, (0, 255, 255), 3)

    def status_callback(self):
        waiting = []
        if self.intrinsics is None:
            waiting.append('camera_info')
        if self.images_seen == 0:
            waiting.append(f'images on {SWEEP_IMAGE_TOPIC} (is the planner or a relay running?)')
        if waiting:
            self.get_logger().warn('Still waiting for: ' + ', '.join(waiting))
            return
        with self.lock:
            counts = {name: len(points) for name, points in self.detections.items()}
        self.get_logger().info(f'{self.images_seen} images in, {self.images_used} used. '
                               f'Detections so far: {counts}')

    # -----------------------------------------------------------------------
    # Geometry
    # -----------------------------------------------------------------------
    def camera_pose(self, header):
        """Return (origin, rotation matrix) of the camera in base_link, or None.

        Tries the image's own frame at the image's own time first. The color
        camera frame may not be in the TF tree (only the depth optical frame is
        connected to the robot), so we then fall back to the depth optical frame.
        """
        frames = [header.frame_id] if header.frame_id else []
        if CAMERA_FRAME not in frames:
            frames.append(CAMERA_FRAME)

        for frame in frames:
            for when in (Time.from_msg(header.stamp), Time()):  # image time, then latest
                try:
                    tf = self.tf_buffer.lookup_transform(
                        BASE_FRAME, frame, when, timeout=Duration(seconds=0.05))
                except TransformException:
                    continue
                t, q = tf.transform.translation, tf.transform.rotation
                origin = np.array([t.x, t.y, t.z])
                rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                if frame == CAMERA_FRAME and header.frame_id != CAMERA_FRAME:
                    origin = origin + rotation @ self.color_in_depth
                    if not self.warned_fallback:
                        self.warned_fallback = True
                        self.get_logger().warn(
                            f'{header.frame_id!r} is not in the TF tree, using {CAMERA_FRAME}. '
                            'Set color_in_depth_xyz to correct for the lens offset.')
                return origin, rotation

        self.get_logger().warn(f'Cannot find the camera pose in {BASE_FRAME}, skipping image',
                               throttle_duration_sec=2.0)
        return None

    def ray(self, u, v, width, height, pose):
        """Return (origin, direction) in base_link of the ray through pixel (u, v).

        The direction is scaled so its component along the camera's optical axis
        is 1, which makes the t in "origin + t * direction" the depth Z.
        """
        fx, fy, cx, cy, info_w, info_h = self.intrinsics
        u, v = u * info_w / width, v * info_h / height  # in case the image was resized
        origin, rotation = pose
        return origin, rotation @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])

    def pixel_to_base(self, u, v, width, height, plane_z, pose):
        """Return the point in base_link where pixel (u, v) looks at the plane z = plane_z."""
        origin, direction = self.ray(u, v, width, height, pose)
        if direction[2] >= -1e-6:  # not looking down
            return None
        t = (plane_z - origin[2]) / direction[2]
        if t <= 0.0:
            return None
        return origin + t * direction

    def estimate_bead_height(self, u, v, diameter_px, width, height, pose):
        """Return bead height above the inside floor in meters, or NaN if it makes no sense."""
        fx, _, _, _, info_w, _ = self.intrinsics
        origin, direction = self.ray(u, v, width, height, pose)
        h = solve_bead_height(diameter_px * info_w / width, fx, origin[2], direction[2],
                              self.table_z + self.floor_thickness,
                              self.d_bottom, self.d_top, self.depth)
        if h is None or not -self.height_margin <= h <= self.depth + self.height_margin:
            return float('nan')
        return float(min(max(h, 0.0), self.depth))

    # -----------------------------------------------------------------------
    # Services
    # -----------------------------------------------------------------------
    def position_of(self, name, observations):
        """Return (x, y, z, bead_height) for one object, with NaN if it was not seen."""
        nan = float('nan')
        if not observations:
            return nan, nan, nan, nan
        x, y, seen, clusters, bead_height = best_cluster(observations)
        if seen < self.min_observations:
            return nan, nan, nan, nan
        if clusters > 1:
            self.get_logger().warn(
                f'{name}: {clusters} separate places match this color, using the one seen '
                f'most ({seen} times). Is something else the same color?')
        top = self.shaker_height if name == 'shaker' else self.cup_height
        return x, y, self.table_z + top, bead_height

    @staticmethod
    def fill(target, xyz):
        target.x, target.y, target.z = (float(v) for v in xyz)

    def locate_callback(self, request, response):
        time.sleep(self.response_delay)  # let the last images of the sweep get processed
        with self.lock:
            snapshot = {name: list(points) for name, points in self.detections.items()}

        summary = []
        # Fill the fields in place so this works whatever vector type the message uses
        for color in COLORS:
            x, y, z, bead_height = self.position_of(color, snapshot[color])
            self.fill(getattr(response.cups, color), (x, y, z))
            if not math.isnan(bead_height):
                self.height_pubs[color].publish(Float32(data=bead_height))
                self.fill_pubs[color].publish(Float32(data=bead_height / self.depth))
                summary.append(f'{color}: beads {bead_height * 100:.1f} cm '
                               f'({bead_height / self.depth:.0%} full)')
            else:
                summary.append(f'{color}: {len(snapshot[color])} detections, no height')
        x, y, z, _ = self.position_of('shaker', snapshot['shaker'])
        self.fill(response.shaker, (x, y, z))

        self.get_logger().info('Answered: ' + '; '.join(summary))
        return response

    def clear_callback(self, request, response):
        with self.lock:
            self.detections = {name: [] for name in self.names}
        response.success = True
        response.message = 'Cleared all detections'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CupVision()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
