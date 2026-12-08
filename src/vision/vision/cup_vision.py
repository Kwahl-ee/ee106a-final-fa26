"""Vision node: finds the cups and the shaker for the planner.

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
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

# ---------------------------------------------------------------------------
# Names shared with the planner (keep these identical to planner.py)
# ---------------------------------------------------------------------------
BASE_FRAME = 'base_link'
CAMERA_FRAME = 'camera_depth_optical_frame'  # broadcast by bringup.launch.py
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'       # from the planner
CUP_SERVICE = '/get_cup_positions'           # we serve this
CLEAR_SERVICE = '/vision/clear_detections'   # optional: forget everything seen so far
DEFAULT_CAMERA_INFO_TOPIC = '/camera/camera/color/camera_info'

COLORS = list(CupPositions.get_fields_and_field_types())

# Detections of the same object closer together than this are the same object
CLUSTER_RADIUS = 0.04  # m

# ---------------------------------------------------------------------------
# Default HSV ranges for the BEADS (OpenCV: H 0-179, S and V 0-255).
# red, green and blue come from hsv_tuner runs on the real beads. The light blue
# cups have low saturation compared to these, which is why S min is high.
# yellow, purple and shaker are untuned placeholders. Override or add colors
# with the hsv_ranges_file parameter.
# ---------------------------------------------------------------------------
DEFAULT_RANGES = {
    'red':    {'h': [[124, 179]], 's_min': 113, 'v_min': 106},
    'green':  {'h': [[27, 90]],   's_min': 193, 'v_min': 29},
    'blue':   {'h': [[109, 151]], 's_min': 227, 'v_min': 63},
    'yellow': {'h': [[23, 35]],   's_min': 100, 'v_min': 70},
    'purple': {'h': [[131, 160]], 's_min': 80,  'v_min': 50},
    'shaker': {'h': [[0, 179]],   's_min': 0, 's_max': 50, 'v_min': 140},
}


def raw_mask(hsv, rng):
    """Return a uint8 mask (255 where the pixel is inside the HSV range), no cleanup."""
    s_min, s_max = rng.get('s_min', 0), rng.get('s_max', 255)
    v_min, v_max = rng.get('v_min', 0), rng.get('v_max', 255)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in rng['h']:
        mask |= cv2.inRange(hsv, (lo, s_min, v_min), (hi, s_max, v_max))
    return mask


def clean_mask(mask):
    """Remove speckle and fill small holes, for solid objects like the shaker."""
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def touches_edge(x, y, w, h, width, height):
    return x <= 0 or y <= 0 or x + w >= width or y + h >= height


def largest_whole_blob(mask, min_area):
    """Return (u, v, area) of the biggest blob that does not touch the image edge, or None."""
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    height, width = mask.shape
    best = None
    for i in range(1, count):  # label 0 is the background
        x, y, w, h, area = stats[i]
        if area < min_area or touches_edge(x, y, w, h, width, height):
            continue
        if best is None or area > best[2]:
            best = (float(centroids[i][0]), float(centroids[i][1]), int(area))
    return best


def bead_disc(mask, close_px, open_px, min_area):
    """Return (u, v, diameter_px, area) of the bead disc in a speckled mask, or None.

    Beads are shiny and small, so their mask is full of holes. A big closing
    joins them into one blob, a smaller opening removes stray pixels, and the
    convex hull fills what is left. The diameter is the one of a circle with the
    same area as the hull. Discs cut off by the image edge are ignored, since
    both their middle and their size would be wrong.
    """
    joined = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_px, close_px)))
    joined = cv2.morphologyEx(
        joined, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_px, open_px)))
    contours, _ = cv2.findContours(joined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    height, width = mask.shape
    best = None
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if touches_edge(x, y, w, h, width, height):
            continue
        hull = cv2.convexHull(contour)
        area = cv2.contourArea(hull)
        if area < min_area or (best is not None and area <= best[3]):
            continue
        m = cv2.moments(hull)
        if m['m00'] == 0:
            continue
        best = (m['m10'] / m['m00'], m['m01'] / m['m00'], 2.0 * math.sqrt(area / math.pi), area)
    return best


def solve_bead_height(diameter_px, fx, origin_z, dir_z, floor_z, d_bottom, d_top, depth):
    """Return how high the beads are above the inside floor of the cup, in meters, or None.

    The beads fill the cup's cross-section, so the disc we see has the same
    diameter as the cup at the bead surface. A Solo cup is a cone: its inside
    diameter grows linearly from d_bottom (at the floor) to d_top (at the rim,
    `depth` above the floor):
        d(h) = d_bottom + k * h,        k = (d_top - d_bottom) / depth
    The camera sees a disc of diameter D pixels when it is Z away from it:
        D = fx * d / Z      =>      d = (D / fx) * Z
    Z is the distance along the optical axis to the bead surface, which is
    linear in h too, because the ray through the disc's middle is a straight
    line (dir_z is the z component of that ray, scaled so that its component
    along the optical axis is 1):
        Z(h) = (floor_z + h - origin_z) / dir_z
    Setting the two expressions for d equal and solving for h gives the formula.
    """
    if dir_z >= -1e-6:  # the ray does not go down
        return None
    k = (d_top - d_bottom) / depth
    a = (floor_z - origin_z) / dir_z  # Z at the floor
    b = 1.0 / dir_z                   # change in Z per meter of height (negative)
    c = diameter_px / fx
    denominator = c * b - k
    if abs(denominator) < 1e-9:
        return None
    return (d_bottom - c * a) / denominator


def best_cluster(points):
    """Group (x, y, area, height) detections by position.

    Return (x, y, n_seen, n_clusters, height). The group seen most often wins,
    which throws away one-off false detections. Height is NaN if no detection
    in the winning group had one.
    """
    clusters = []
    for point in points:
        for cluster in clusters:
            cx = float(np.mean([p[0] for p in cluster]))
            cy = float(np.mean([p[1] for p in cluster]))
            if math.hypot(point[0] - cx, point[1] - cy) < CLUSTER_RADIUS:
                cluster.append(point)
                break
        else:
            clusters.append([point])
    best = max(clusters, key=lambda c: (len(c), sum(p[2] for p in c)))
    heights = [p[3] for p in best if not math.isnan(p[3])]
    return (float(np.median([p[0] for p in best])),
            float(np.median([p[1] for p in best])),
            len(best), len(clusters),
            float(np.median(heights)) if heights else float('nan'))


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

        self.height_pubs = {c: self.create_publisher(Float32, f'/bead_height/{c}', 1)
                            for c in COLORS}
        self.fill_pubs = {c: self.create_publisher(Float32, f'/fill_fraction/{c}', 1)
                          for c in COLORS}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        group = ReentrantCallbackGroup()  # so the service can wait while images keep arriving
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback, 1,
                                 callback_group=group)
        self.create_subscription(Image, SWEEP_IMAGE_TOPIC, self.image_callback, 10,
                                 callback_group=group)
        self.create_service(GetCupPositions, CUP_SERVICE, self.locate_callback,
                            callback_group=group)
        self.create_service(Trigger, CLEAR_SERVICE, self.clear_callback, callback_group=group)

        self.get_logger().info(f'Looking for {self.names}, serving {CUP_SERVICE}')

    # -----------------------------------------------------------------------
    # Images in
    # -----------------------------------------------------------------------
    def camera_info_callback(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def image_callback(self, msg):
        if time.monotonic() - self.last_processed < 1.0 / self.max_rate_hz:
            return
        if self.intrinsics is None:
            self.get_logger().warn('No camera_info yet, skipping image', throttle_duration_sec=2.0)
            return
        pose = self.camera_pose(msg.header)
        if pose is None:
            return
        self.last_processed = time.monotonic()

        hsv = cv2.cvtColor(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), cv2.COLOR_BGR2HSV)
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
                point = self.pixel_to_base(u, v, width, height,
                                           self.table_z + self.shaker_height, pose)
                bead_height = float('nan')
            else:
                disc = bead_disc(mask, self.bead_close_px, self.bead_open_px, self.min_blob_area)
                if disc is None:
                    continue
                u, v, diameter, area = disc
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
