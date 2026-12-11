"""vision_node: finds the cups and the shaker for the planner.

Serves the two actions described in cup_interfaces/README.md:

  /find_cups   Sent once, when the planner's sweep over the table is over.
               Answers with the rough position of what was seen in the sweep
               images, best seen first, and what each looked like: a bead
               color or "shaker".
  /refine_cup  Sent each time the arm has stopped with the camera straight
               above one of those rough positions. Answers with what is there
               (a bead color, or "shaker") and exactly where.

Images come from the planner on /sweep/image_raw, unchanged from the RealSense.
For each image we look up where the camera was in TF at the image's own stamp,
then find every bead disc in it (see detection.py) and cast their middles onto
the right plane to get (x, y) in base_link. How high the table is comes from
the sweep too: in each image's aligned depth, the table is the plane most
points lie on (RANSAC, see detection.table_plane), and /find_cups reports it
to the planner. Without depth images the table_z parameter is used. The
shaker can be found in the aligned
depth image instead: it is the round patch of points standing higher than the
cups. shaker_mode:=leftover needs no depth: everything that is not the color
of the table is a thing, and a thing with no beads of a known color in it is
the shaker. shaker_mode:=hsv finds the shaker by a color range of its own.

Only images taken with the camera close to straight down are used. During a
closer look it must also be still. During the sweep the planner moves the
camera along the table without stopping, so there it only has to be slower
than sweep_max_speed: the rough positions that come out are good enough to
tell the planner where to look more closely.

Spun with a MultiThreadedExecutor and a ReentrantCallbackGroup, so the action
callbacks can wait for new images while the image callback keeps running.
"""
import array
import collections
import inspect
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from cup_interfaces.action import FindCups, RefineCup
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from vision.detection import (DEFAULT_RANGES, DEFAULT_TAPE_RANGE, SHAKER_LABEL, SPOON_LABEL,
                              TAPE_LABEL, Detector, cluster, disc_mask, heights_in,
                              pixel_to_plane, table_plane, tape_blobs)

BASE_FRAME = 'base_link'
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'
FIND_CUPS_ACTION = '/find_cups'
REFINE_CUP_ACTION = '/refine_cup'
CLEAR_SERVICE = '/vision/clear_detections'
SNAPSHOT_SERVICE = '/vision/save_snapshot'
# What the node sees and answers, for path_planning's run_logger to keep (the
# format is in path_planning/run_events.py). Latched, as the planner's are.
EVENTS_TOPIC = '/bartender/events'
EVENTS_QOS = QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
DEFAULT_CAMERA_INFO_TOPIC = '/camera/camera/color/camera_info'
# Depth lined up pixel for pixel with the color image. Needs the camera
# launched with align_depth.enable:=true
DEFAULT_DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'

# How far back we look in TF to tell whether the camera was moving
MOTION_CHECK_SEC = 0.1

# The table height counts as measured once this many sweep images gave one,
# and the middle half of them agree to within this many meters
TABLE_MIN_IMAGES = 3
TABLE_MAX_SPREAD = 0.01

# A place is a cup if beads of one color were seen there in at least this
# share of the images it was seen in. Otherwise it is the shaker.
BEADS_SHARE = 0.3

# The sweep starts and stops slowly, so things near its ends are in many more
# images than things in the middle. To compare how well two places were seen,
# count the camera positions they were seen from instead: positions closer
# than this, in meters, count once.
VIEW_STEP = 0.03


def bgr_to_msg(image, header):
    """Return a sensor_msgs/Image holding a BGR uint8 OpenCV image.

    Built by hand instead of with cv_bridge's cv2_to_imgmsg, which fails with
    "KeyError: 16" when the Python cv2 is OpenCV 5: cv_bridge is built for
    OpenCV 4, and the two number the image types differently.
    """
    msg = Image()
    msg.header = header
    msg.height, msg.width = image.shape[:2]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    # an array, not bytes: the message then takes it as it is, without
    # checking every byte one at a time
    msg.data = array.array('B', np.ascontiguousarray(image, dtype=np.uint8).tobytes())
    return msg


def camera_still(pose_now, pose_before, max_move, max_turn):
    """True if the camera moved less than max_move meters and max_turn radians."""
    (origin_now, rot_now), (origin_before, rot_before) = pose_now, pose_before
    moved = float(np.linalg.norm(origin_now - origin_before))
    turned = Rotation.from_matrix(rot_before.T @ rot_now).magnitude()
    return moved <= max_move and turned <= max_turn


def looking_down(rotation, max_tilt):
    """True if the optical axis (z of the optical frame) is within max_tilt of straight down."""
    return rotation[2, 2] <= -math.cos(max_tilt)


# Parameter names for the Detector settings whose names are too short to
# stand on their own; the rest are named as in Detector
PARAM_NAMES = {'d_top': 'cup_inner_top_diameter', 'd_bottom': 'cup_inner_bottom_diameter',
               'floor_thickness': 'cup_floor_thickness'}


def detector_defaults():
    """Return {setting: default} for every Detector setting that is a parameter.

    table_box is left out: it comes from table_center, table_size and table_margin.
    """
    return {name: p.default for name, p in inspect.signature(Detector).parameters.items()
            if p.default is not inspect.Parameter.empty and name != 'table_box'}


def plain(value):
    """Return `value` as json can write it: tuples as lists, numpy as Python, NaN as None."""
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if hasattr(value, 'tolist'):
        return plain(value.tolist())
    if isinstance(value, float):
        return round(value, 5) if math.isfinite(value) else None
    return value


def event_line(kind, **fields):
    """Return one event as a line of JSON, as path_planning/run_events.py writes them."""
    event = {'t': round(time.time(), 3), 'source': 'vision', 'kind': kind}
    event.update({k: plain(v) for k, v in fields.items()})
    return json.dumps(event, separators=(',', ':'))


def thing_label(labels, spoon_min_seen=1, shaker_min_share=0.0):
    """Return what a group of detections in one place is, from {label: times seen}.

    Beads of a color are something we saw; "shaker" can just mean no beads
    were seen there in that image. So the group is a cup of its most-seen
    color if that color is in at least BEADS_SHARE of its detections, and the
    shaker only if not. A thing with no beads is the spoon standing on the
    table if it was taken for the spoon in at least spoon_min_seen images, or
    if fewer than shaker_min_share of all its detections said shaker (the
    spoon's readings are mixed: shaker, spoon, a bead color now and then;
    the shaker's are steady). Else it is the shaker.
    """
    no_beads = {label: n for label, n in labels.items() if label in (SHAKER_LABEL, SPOON_LABEL)}
    colors = {label: n for label, n in labels.items() if label not in no_beads}
    mixed = no_beads.get(SHAKER_LABEL, 0) < shaker_min_share * sum(labels.values())
    spoon = no_beads.get(SPOON_LABEL, 0) >= spoon_min_seen or mixed
    other = SPOON_LABEL if spoon else SHAKER_LABEL
    if not colors:
        return other
    color = max(colors, key=colors.get)
    if no_beads and colors[color] < BEADS_SHARE * sum(labels.values()):
        return other
    return color


def in_box(x, y, box):
    """True if (x, y) is inside box = (x_min, x_max, y_min, y_max), or there is no box."""
    return box is None or (box[0] <= x <= box[1] and box[2] <= y <= box[3])


def views(detections):
    """Return from how many camera positions the detections were made.

    Each detection is (x, y, label, camera_x, camera_y). Camera positions
    within VIEW_STEP of each other count once. Detections with no camera
    position all count as one.
    """
    return len({(round(d[3] / VIEW_STEP), round(d[4] / VIEW_STEP)) if len(d) >= 5 else None
                for d in detections})


def shaker_share(labels):
    """Return the share of a group's detections that said shaker."""
    return labels.get(SHAKER_LABEL, 0) / max(1, sum(labels.values()))


def rough_positions(detections, radius, min_seen, box=None, spoon_min_seen=1,
                    shaker_min_share=0.0, shaker_fallback_share=0.0):
    """Turn the sweep detections into one place for each color and one for the shaker.

    `detections` is a list of (x, y, label, camera_x, camera_y). Detections
    outside `box` (x_min, x_max, y_min, y_max) are off the table and are
    dropped first. The rest are grouped by position whatever their labels,
    and each group gets one label (see thing_label). There is one cup of each
    color and one shaker, so of the groups with the same label only the one
    seen best with that label is kept: a second "shaker" is a reflection, the
    edge of the table, or a cup whose beads were missed in a few images.
    Seen best means from the most camera positions (see views), and in the
    most images if that is a tie.

    Returns (kept, dropped), each a list of (x, y, n_seen, labels, label,
    n_views): n_seen is in how many images the group was seen as `label`,
    n_views from how many camera positions, and labels maps every label seen
    there to how often. Groups seen in fewer than min_seen images are left
    out of both as noise. The spoon is placed from its spoon detections only
    (they are at the spoon's top), but it is enough that the group as a whole
    was seen in min_seen images (see thing_label).
    If every thing without beads came out as the spoon (none had
    shaker_min_share of shaker readings), the one with the fewest spoon
    readings, then the most shaker readings, is the shaker, but only if at
    least shaker_fallback_share of its readings said shaker. A thing that
    reads mostly spoon stays the spoon, and the planner is told there is no
    shaker rather than being sent to stir in the spoon.
    """
    groups = []
    for group in cluster([d for d in detections if in_box(d[0], d[1], box)], radius):
        labels = dict(collections.Counter(p[2] for p in group))  # logged as a dict
        label = thing_label(labels, spoon_min_seen, shaker_min_share)
        if (len(group) if label == SPOON_LABEL else
                sum(p[2] == label for p in group)) >= min_seen:
            groups.append([group, labels, label])
    spoons = [g for g in groups if g[2] == SPOON_LABEL]
    if spoons and not any(g[2] == SHAKER_LABEL for g in groups):
        best = min(spoons, key=lambda g: (g[1].get(SPOON_LABEL, 0), -shaker_share(g[1])))
        if best[1].get(SHAKER_LABEL, 0) >= min_seen \
                and shaker_share(best[1]) >= shaker_fallback_share:
            best[2] = SHAKER_LABEL

    things = []
    for group, labels, label in groups:
        agreed = [p for p in group if p[2] == label]
        if not agreed:  # a spoon told by its mixed readings: place it by its no-bead ones
            agreed = [p for p in group if p[2] in (SHAKER_LABEL, SPOON_LABEL)] or group
        things.append((float(np.median([p[0] for p in agreed])),
                       float(np.median([p[1] for p in agreed])), len(agreed), labels, label,
                       views(agreed)))

    things.sort(key=lambda thing: (thing[5], thing[2]), reverse=True)  # best seen first
    kept, dropped = [], []
    for thing in things:
        taken = any(other[4] == thing[4] for other in kept)
        (dropped if taken else kept).append(thing)
    return kept, dropped


def refine_answer(detections, rough, search_radius, cluster_radius, detector,
                  spoon_min_seen=1, shaker_min_share=0.0):
    """Pick the thing under the camera from the detections made since arriving.

    `detections` is a list of (x, y, label, camera_x, camera_y, bead_height).
    Returns (found, label, (x, y, z), bead_height): the last is how high the
    beads stand above the inside floor of the cup in meters, the median over
    the images that gave one, and NaN for the shaker or if none did.
    The thing is the group of detections nearest `rough` among the groups seen
    at least half as often as the most-seen one (so a one-off false detection
    does not win just by being near). Its label comes from thing_label, and
    its position is the median of the detections with that label.
    """
    near = [d for d in detections if math.hypot(d[0] - rough[0], d[1] - rough[1]) <= search_radius]
    if not near:
        return False, '', (0.0, 0.0, 0.0), math.nan
    groups = cluster(near, cluster_radius)
    most = len(groups[0])
    candidates = [g for g in groups if len(g) * 2 >= most]

    def distance(group):
        return math.hypot(float(np.median([p[0] for p in group])) - rough[0],
                          float(np.median([p[1] for p in group])) - rough[1])

    group = min(candidates, key=distance)
    labels = collections.Counter(p[2] for p in group)
    label = thing_label(labels, spoon_min_seen, shaker_min_share)
    agreed = [p for p in group if p[2] == label]
    if not agreed:  # as in rough_positions
        agreed = [p for p in group if p[2] in (SHAKER_LABEL, SPOON_LABEL)] or group
    x = float(np.median([p[0] for p in agreed]))
    y = float(np.median([p[1] for p in agreed]))
    heights = [p[5] for p in agreed if len(p) > 5 and not math.isnan(p[5])]
    bead_height = float(np.median(heights)) if heights else math.nan
    return True, label, (x, y, detector.top_z(label)), bead_height


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision')

        # Every Detector setting is a parameter of the same name, with
        # Detector's own default (see Detector and vision_params.yaml for what
        # each does). The measurements must match the constants at the top of
        # planner_node.py.
        settings = {}
        for name, default in detector_defaults().items():
            value = self.declare_parameter(PARAM_NAMES.get(name, name), default).value
            settings[name] = type(default)(value)
        shaker_mode = settings['shaker_mode']
        table_z = settings['table_z']

        self.max_rate_hz = float(self.declare_parameter('max_rate_hz', 5.0).value)
        ranges_file = self.declare_parameter('hsv_ranges_file', '').value
        camera_info_topic = self.declare_parameter(
            'camera_info_topic', DEFAULT_CAMERA_INFO_TOPIC).value
        # Measure the table height from the depth images of the sweep, instead
        # of trusting table_z. Needs the camera launched with
        # align_depth.enable:=true; without depth images table_z is used.
        self.estimate_table = bool(self.declare_parameter('estimate_table', True).value)
        # A flat surface further than this from table_z is not the table (the floor, say)
        self.table_max_change = float(self.declare_parameter('table_max_change', 0.30).value)
        self.table_param = table_z
        self.table_heights = []     # the table's height in each sweep image so far
        self.table_measured = False  # enough images, and they agree
        self.table_frozen = False    # set by /find_cups: the planner has taken the height
        depth_topic = self.declare_parameter('depth_topic', DEFAULT_DEPTH_TOPIC).value
        # A depth image must be this close in time to the color image to be used
        self.max_depth_lag = float(self.declare_parameter('max_depth_lag_sec', 0.1).value)
        # Where things can be: the planner's search area (TABLE_CENTER,
        # TABLE_SIZE) plus a margin. Sweep detections outside it are dropped,
        # and so are depth points when looking for the shaker.
        center = [float(c) for c in self.declare_parameter('table_center', [0.0, 0.55]).value]
        size = [float(c) for c in self.declare_parameter('table_size', [0.70, 0.40]).value]
        margin = float(self.declare_parameter('table_margin', 0.03).value)
        table_box = (center[0] - size[0] / 2 - margin, center[0] + size[0] / 2 + margin,
                     center[1] - size[1] / 2 - margin, center[1] + size[1] / 2 + margin)
        self.table_box = table_box
        # /vision/save_snapshot writes the next usable image here
        self.snapshot_dir = self.declare_parameter('snapshot_dir', '/tmp').value

        # Which images to use: only ones taken with the camera looking straight
        # down and holding still
        self.max_tilt = math.radians(float(self.declare_parameter('max_tilt_deg', 8.0).value))
        self.max_speed = float(self.declare_parameter('max_speed', 0.03).value)  # m/s
        # Where the camera was is normally looked up in TF at the image's own
        # time stamp. If the camera's clock and the arm's clock disagree (the
        # lookup fails with "extrapolation into the past/future"), set this to
        # use the newest transform instead. That is only right while the arm
        # is still, which the stillness check below makes sure of.
        self.use_latest_tf = bool(self.declare_parameter('use_latest_tf', False).value)
        self.max_turn_rate = math.radians(
            float(self.declare_parameter('max_turn_rate_deg', 10.0).value))  # deg/s
        # The sweep does not stop, so its images are taken on the move. They
        # are used if the camera was slower than this. The limits above are
        # for the closer looks, where the arm has stopped.
        self.sweep_max_speed = float(self.declare_parameter('sweep_max_speed', 0.45).value)
        self.sweep_max_turn_rate = math.radians(
            float(self.declare_parameter('sweep_max_turn_rate_deg', 45.0).value))

        # Find: detections closer than this are the same thing
        self.cluster_radius = float(self.declare_parameter('cluster_radius', 0.04).value)
        self.min_observations = int(self.declare_parameter('min_observations', 3).value)
        # a thing with no beads is the spoon if seen as the spoon in this many images
        self.spoon_min_seen = int(self.declare_parameter('spoon_min_seen', 1).value)
        # ... or if less than this share of its detections said shaker
        self.shaker_min_share = float(self.declare_parameter('shaker_min_share', 0.95).value)
        # if no thing is the shaker, the least spoon-like one is, if this share said shaker
        self.shaker_fallback_share = float(
            self.declare_parameter('shaker_fallback_share', 0.5).value)
        # The planner's last Look can end a moment before its last image arrives
        self.response_delay = float(self.declare_parameter('response_delay_sec', 0.3).value)
        # A sweep image this long after the last one means a new run: forget the old one
        self.stale_after = float(self.declare_parameter('stale_after_sec', 10.0).value)

        # Refine: how long to look, and how far from the rough position to search
        self.refine_sec = float(self.declare_parameter('refine_sec', 1.0).value)
        self.refine_min_images = int(self.declare_parameter('refine_min_images', 3).value)
        self.refine_timeout = float(self.declare_parameter('refine_timeout_sec', 5.0).value)
        self.search_radius = float(self.declare_parameter('search_radius', 0.08).value)

        # /refine_cup with want "tape": the blue tape on the base of the spoon
        # standing bowl down in the shaker. tape_height is from the table up
        # to it (the spoon leans, so a little under its length), only used to
        # place it: which side of the shaker it is on does not depend on it
        # when the camera is straight above the shaker. MEASURE
        self.tape_height = float(self.declare_parameter('tape_height', 0.21).value)
        # The tape stands above the shaker's top, on the spoon. A patch of its
        # color that the depth image puts lower than this far above the
        # shaker's top is something else: blue beads in the shaker, a cup
        self.tape_min_above = float(self.declare_parameter('tape_min_above', 0.01).value)
        self.tape_min_area = int(self.declare_parameter('tape_min_area', 25).value)  # pixels
        # tape further than this from the shaker's middle is something else
        self.tape_search_radius = float(self.declare_parameter('tape_search_radius', 0.09).value)

        ranges = dict(DEFAULT_RANGES)
        if ranges_file:
            with open(ranges_file, encoding='utf-8') as f:
                ranges.update(yaml.safe_load(f) or {})
        if shaker_mode == 'hsv' and SHAKER_LABEL not in ranges:
            self.get_logger().error('No HSV range for the shaker: it will never be found')
        elif shaker_mode not in ('hsv', 'depth', 'leftover'):
            self.get_logger().error(
                f'shaker_mode must be leftover, depth or hsv, not {shaker_mode}')

        self.tape_range = ranges.get(TAPE_LABEL, DEFAULT_TAPE_RANGE)
        self.detector = Detector(ranges, table_box=table_box, **settings)

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        # (x, y, label, camera_x, camera_y) from every usable image since the last find
        self.sweep = []
        self.refining = None       # while a RefineCup goal runs: the same, since it started
        self.refine_want = ''      # what that goal asked for: '' or TAPE_LABEL
        self.refine_rough = (0.0, 0.0)  # and the place it is about
        self.refine_images = 0     # usable images since the RefineCup goal started
        self.refine_since = None   # rclpy Time the RefineCup goal started
        self.intrinsics = None     # (fx, fy, cx, cy, width, height)
        self.depths = collections.deque(maxlen=10)  # (stamp in s, depth image msg)
        self.want_snapshot = False
        self.last_processed = 0.0
        self.last_sweep_image = None
        self.images_seen = 0
        self.images_used = 0
        self.skipped = {'tilted': 0, 'moving': 0, 'no tf': 0}

        # Publish /vision/debug_image with every detection drawn on it (view it in
        # rqt_image_view). Turn on with: --ros-args -p debug_image:=true
        self.debug_image = bool(self.declare_parameter('debug_image', False).value)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', 1)
        self.events_pub = self.create_publisher(String, EVENTS_TOPIC, EVENTS_QOS)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        group = ReentrantCallbackGroup()
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(Image, SWEEP_IMAGE_TOPIC, self.image_callback, 10,
                                 callback_group=group)
        # the shaker is found in depth, or the spoon is told from it by height
        self.use_depth = shaker_mode == 'depth' or self.detector.wants_depth()
        if self.use_depth or self.estimate_table:
            self.create_subscription(Image, depth_topic, self.depth_callback,
                                     qos_profile_sensor_data, callback_group=group)
        self.find_server = ActionServer(
            self, FindCups, FIND_CUPS_ACTION, self.find_callback, callback_group=group,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.REJECT)
        self.refine_server = ActionServer(
            self, RefineCup, REFINE_CUP_ACTION, self.refine_callback, callback_group=group,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.REJECT)
        self.create_service(Trigger, CLEAR_SERVICE, self.clear_callback, callback_group=group)
        self.create_service(Trigger, SNAPSHOT_SERVICE, self.snapshot_callback,
                            callback_group=group)

        self.create_timer(5.0, self.status_callback, callback_group=group)
        self.get_logger().info(
            f'Looking for {sorted(ranges)}, serving {FIND_CUPS_ACTION} and {REFINE_CUP_ACTION}')

    # -----------------------------------------------------------------------
    # Images in
    # -----------------------------------------------------------------------
    def camera_info_callback(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def depth_callback(self, msg):
        with self.lock:
            self.depths.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, msg))

    def depth_for(self, stamp):
        """Depth image in meters closest in time to `stamp`, or None."""
        when = stamp.nanoseconds * 1e-9
        with self.lock:
            best = min(self.depths, key=lambda d: abs(d[0] - when), default=None)
        if best is None or abs(best[0] - when) > self.max_depth_lag:
            self.get_logger().warn(
                'No depth image to go with this color image. Is the camera launched with '
                'align_depth.enable:=true? Without it the table height is not measured, '
                'shaker_mode depth finds no shaker and the spoon is told from the shaker '
                'by its shape only', throttle_duration_sec=5.0)
            return None
        depth = self.bridge.imgmsg_to_cv2(best[1], 'passthrough')
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) * 0.001  # millimeters
        return depth.astype(np.float32)

    def image_callback(self, msg):
        self.images_seen += 1
        if time.monotonic() - self.last_processed < 1.0 / self.max_rate_hz:
            return
        if self.intrinsics is None:
            self.get_logger().warn('No camera_info yet, skipping image', throttle_duration_sec=2.0)
            return
        stamp = Time.from_msg(msg.header.stamp)
        # the time to ask TF about: when the image was taken, or the newest it has
        when = self.latest_tf_time(msg.header.frame_id) if self.use_latest_tf else stamp
        pose = self.camera_pose(msg.header.frame_id, when) if when is not None else None
        if pose is None:
            self.skipped['no tf'] += 1
            return
        if not looking_down(pose[1], self.max_tilt):
            self.skipped['tilted'] += 1
            return
        before = None
        if when.nanoseconds > MOTION_CHECK_SEC * 1e9:  # 0 if every transform is static
            before = self.camera_pose(msg.header.frame_id,
                                      when - Duration(seconds=MOTION_CHECK_SEC), quiet=True)
        # a closer look needs the camera still, the sweep only needs it not too fast
        closer_look = self.refining is not None
        max_speed = self.max_speed if closer_look else self.sweep_max_speed
        max_turn_rate = self.max_turn_rate if closer_look else self.sweep_max_turn_rate
        if before is not None and not camera_still(
                pose, before, max_speed * MOTION_CHECK_SEC, max_turn_rate * MOTION_CHECK_SEC):
            self.skipped['moving'] += 1
            return
        self.last_processed = time.monotonic()
        self.images_used += 1

        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        debug = bgr.copy() if self.debug_image else None
        measuring = self.estimate_table and not self.table_frozen
        depth = self.depth_for(stamp) if self.use_depth or measuring else None
        if measuring and depth is not None:
            self.measure_table(depth, pose)  # before detect, which casts onto the table
        # with where the camera was, to count the positions a thing was seen from
        camera_x, camera_y = float(pose[0][0]), float(pose[0][1])
        if closer_look and self.refine_want == TAPE_LABEL:
            found = self.find_tape(bgr, pose, debug, depth)
            found = [(x, y, TAPE_LABEL, camera_x, camera_y, math.nan) for x, y in found]
        else:
            found = [(x, y, label, camera_x, camera_y, bead_height)
                     for label, x, y, _, bead_height, *_ in
                     self.detector.detect(bgr, self.intrinsics, pose, debug, depth=depth)]
        if self.want_snapshot:
            self.want_snapshot = False
            self.save_snapshot(bgr, depth, pose, found)
        self.event('seen', phase='refine' if closer_look else 'sweep', camera=pose[0],
                   things=[(label, x, y, bead_height) for x, y, label, _, _, bead_height in found],
                   measured=self.detector.thing_stats)

        with self.lock:
            if self.refining is not None:
                # taken after the arm stopped (by arrival time if the stamps
                # cannot be trusted)
                if (self.get_clock().now() if self.use_latest_tf else stamp) >= self.refine_since:
                    self.refining.extend(found)
                    self.refine_images += 1
            else:
                now = time.monotonic()
                if (self.last_sweep_image is not None
                        and now - self.last_sweep_image > self.stale_after and self.sweep):
                    self.get_logger().info('New sweep, forgetting the old one')
                    self.sweep = []
                self.last_sweep_image = now
                self.sweep.extend(found)

        if debug is not None:
            self.debug_pub.publish(
                bgr_to_msg(cv2.resize(debug, None, fx=0.5, fy=0.5), msg.header))

    def find_tape(self, bgr, pose, debug=None, depth=None):
        """Return [(x, y)] of the spoon's tape in this image: one place, or none.

        The biggest patch of tape color within tape_search_radius of the
        place the planner asked about, cast onto the height the tape is at.
        With a depth image, a patch that it puts lower than tape_min_above
        over the shaker's top is passed over (blue beads in the shaker); a
        patch with too few depth readings to tell is taken as it is.
        """
        height, width = bgr.shape[:2]
        plane_z = self.detector.table_z + self.tape_height
        lowest = self.detector.table_z + self.detector.shaker_height + self.tape_min_above
        if depth is not None and depth.shape[:2] != (height, width):
            depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
        for u, v, area in tape_blobs(bgr, self.tape_range, self.tape_min_area):
            point = pixel_to_plane(u, v, self.intrinsics, width, height, plane_z, pose)
            if point is None or math.hypot(point[0] - self.refine_rough[0],
                                           point[1] - self.refine_rough[1]) \
                    > self.tape_search_radius:
                continue
            if depth is not None:
                patch = disc_mask(bgr.shape, u, v, 2.0 * math.sqrt(area / math.pi))
                z = heights_in(depth, patch, self.intrinsics, pose)
                if len(z) >= max(5, 0.2 * np.count_nonzero(patch)) and np.median(z) < lowest:
                    continue
            if debug is not None:
                cv2.circle(debug, (int(u), int(v)), int(math.sqrt(area / math.pi)) + 6,
                           (255, 0, 255), 3)
                cv2.putText(debug, TAPE_LABEL, (int(u) + 10, int(v) - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 255), 2)
            return [(float(point[0]), float(point[1]))]
        return []

    def measure_table(self, depth, pose):
        """Take the table's height from one depth image and use the middle one so far."""
        fit = table_plane(depth, self.intrinsics, pose)
        if fit is None:
            return  # no one flat, level surface fills this image
        z = fit[0]
        if abs(z - self.table_param) > self.table_max_change:
            self.get_logger().warn(
                f'The flat surface in view is at z = {z:.3f} m, over '
                f'{self.table_max_change:.2f} m from table_z = {self.table_param:.3f}: not '
                'taking it for the table', throttle_duration_sec=5.0)
            return
        with self.lock:
            self.table_heights.append(z)
            low, middle, high = np.percentile(self.table_heights, [25, 50, 75])
            count = len(self.table_heights)
        # used from the first image on, so every detection of a sweep is cast
        # onto the same table; reported as measured only once the images agree
        self.detector.table_z = float(middle)
        measured = count >= TABLE_MIN_IMAGES and high - low <= TABLE_MAX_SPREAD
        if measured and not self.table_measured:
            self.event('table', z=float(middle), images=count)
            self.get_logger().info(
                f'Table top measured at z = {middle:.3f} m in {BASE_FRAME} '
                f'(the table_z parameter says {self.table_param:.3f})')
        self.table_measured = bool(measured)

    def reset_table(self):
        with self.lock:
            self.table_heights = []
        self.table_measured = False
        self.table_frozen = False
        self.detector.table_z = self.table_param

    def latest_tf_time(self, frame):
        """Return the time of the newest base_link -> `frame` transform, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, frame, Time())
        except TransformException as error:
            self.get_logger().warn(f'No {BASE_FRAME} -> {frame} at all: {error}',
                                   throttle_duration_sec=2.0)
            return None
        return Time.from_msg(tf.header.stamp)

    def camera_pose(self, frame, when, quiet=False):
        """Return (origin, rotation matrix) of `frame` in base_link at `when`, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                BASE_FRAME, frame, when, timeout=Duration(seconds=0.05))
        except TransformException as error:
            if not quiet:
                self.get_logger().warn(
                    f'No {BASE_FRAME} -> {frame} for this image: {error}. If this keeps '
                    'coming with "extrapolation", the camera and arm clocks disagree: '
                    'run with -p use_latest_tf:=true', throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return (np.array([t.x, t.y, t.z]),
                Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix())

    def status_callback(self):
        if self.intrinsics is None:
            self.get_logger().warn('Still waiting for camera_info')
        if self.images_seen == 0:
            return  # images only come during the sweep and the closer looks
        with self.lock:
            in_sweep = len(self.sweep)
        self.get_logger().info(
            f'{self.images_seen} images in, {self.images_used} used, skipped {self.skipped}. '
            f'{in_sweep} sweep detections waiting', throttle_duration_sec=30.0)

    # -----------------------------------------------------------------------
    # Actions
    # -----------------------------------------------------------------------
    def find_callback(self, goal_handle):
        time.sleep(self.response_delay)  # let the last images of the sweep get processed
        with self.lock:
            detections, self.sweep = self.sweep, []
        positions, dropped = rough_positions(
            detections, self.cluster_radius, self.min_observations, self.table_box,
            self.spoon_min_seen, self.shaker_min_share, self.shaker_fallback_share)
        # what the sweep saw outside the table area, to tell the user about
        outside = [d for d in detections if not in_box(d[0], d[1], self.table_box)]
        off_table = sum(rough_positions(outside, self.cluster_radius, self.min_observations), [])
        # best seen first. The planner looks at the first of each label, and
        # at the others only if that one turns out not to be it.
        ranked = sorted(positions + dropped, key=lambda thing: (thing[5], thing[2]), reverse=True)

        # The planner takes the table height from this answer, so it must not
        # change afterwards. If it was not measured, go back to the parameter,
        # which is also what the planner then uses.
        self.table_frozen = True
        if not self.table_measured:
            self.detector.table_z = self.table_param

        result = FindCups.Result()
        result.positions = [Point(x=thing[0], y=thing[1], z=0.0) for thing in ranked]
        result.labels = [thing[4] for thing in ranked]
        result.table_z = float(self.detector.table_z)
        result.table_measured = self.table_measured
        if self.table_measured:
            self.get_logger().info(f'Find: table top at z = {result.table_z:.3f} m, measured '
                                   f'in {len(self.table_heights)} images')
        elif self.estimate_table:
            self.get_logger().warn(f'Find: table height not measured, using table_z = '
                                   f'{result.table_z:.3f} m')
        self.get_logger().info(
            f'Find: {len(detections)} detections in the sweep ({len(outside)} off the table), '
            f'{len(positions)} things seen in at least {self.min_observations} images:')
        for x, y, seen, labels, label, places in positions:
            self.get_logger().info(
                f'  {label} at ({x:.3f}, {y:.3f}), seen from {places} camera positions in '
                f'{seen} images (all labels: {labels})')
        for x, y, seen, labels, label, places in dropped:
            self.get_logger().warn(
                f'  second choice: another {label} at ({x:.3f}, {y:.3f}), seen from only '
                f'{places} camera positions in {seen} images (all labels: {labels})')
        for x, y, seen, labels, label, places in off_table:
            box = self.table_box
            self.get_logger().warn(
                f'  off the table, not reported: {label} at ({x:.3f}, {y:.3f}) in {seen} '
                f'images. The table area is x {box[0]:.2f} to {box[1]:.2f}, y {box[2]:.2f} to '
                f'{box[3]:.2f}: if this is a cup, table_center and table_size are wrong')
        self.event('find', table_z=result.table_z, table_measured=result.table_measured,
                   detections=len(detections),
                   kept=[(label, x, y, seen, places)
                         for x, y, seen, _, label, places in positions],
                   second_choice=[(label, x, y, seen, places)
                                  for x, y, seen, _, label, places in dropped],
                   # what each place was seen as, how often: see shaker_min_share
                   labels=[(label, x, y, counts)
                           for x, y, _, counts, label, _ in positions + dropped],
                   off_table=[(label, x, y, seen) for x, y, seen, _, label, _ in off_table])
        goal_handle.succeed()
        return result

    def refine_callback(self, goal_handle):
        rough = (goal_handle.request.rough.x, goal_handle.request.rough.y)
        want = goal_handle.request.want
        start = time.monotonic()
        with self.lock:
            self.refine_want, self.refine_rough = want, rough
            self.refining = []
            self.refine_images = 0
            self.refine_since = self.get_clock().now()
        try:
            while rclpy.ok():
                elapsed = time.monotonic() - start
                with self.lock:
                    images = self.refine_images
                if elapsed >= self.refine_sec and images >= self.refine_min_images:
                    break
                if elapsed >= self.refine_timeout:
                    self.get_logger().warn(
                        f'Only {images} usable images in {self.refine_timeout:.0f} s above '
                        f'({rough[0]:.3f}, {rough[1]:.3f})')
                    break
                time.sleep(0.05)
        finally:
            with self.lock:
                detections, self.refining = self.refining, None
                images = self.refine_images

        if want == TAPE_LABEL:
            return self.tape_answer(goal_handle, rough, detections, images)
        found, label, (x, y, z), bead_height = refine_answer(
            detections, rough, self.search_radius, self.cluster_radius, self.detector,
            self.spoon_min_seen, self.shaker_min_share)
        result = RefineCup.Result()
        result.found = found
        result.label = label
        result.position = Point(x=x, y=y, z=z)
        result.bead_height = bead_height
        if found:
            beads = '' if math.isnan(bead_height) else (
                f', beads {bead_height * 100:.1f} cm deep, their top '
                f'{self.detector.bead_diameter(bead_height) * 100:.1f} cm across')
            self.get_logger().info(f'Refine ({rough[0]:.3f}, {rough[1]:.3f}): {label} '
                                   f'at ({x:.3f}, {y:.3f}){beads}')
        else:
            self.get_logger().warn(f'Refine ({rough[0]:.3f}, {rough[1]:.3f}): nothing there')
        self.event('refine', rough=rough, found=found, label=label, position=(x, y, z),
                   bead_height=bead_height, detections=len(detections))
        goal_handle.succeed()  # always end with a result, the planner has no timeout
        return result

    def tape_answer(self, goal_handle, rough, detections, images):
        """End a RefineCup goal that asked for the spoon's tape. Returns its result.

        Found if the tape was seen in at least a third of the images looked at;
        its place is the median over them.
        """
        result = RefineCup.Result()
        result.label = TAPE_LABEL
        result.bead_height = math.nan
        result.found = bool(detections) and 3 * len(detections) >= images
        if result.found:
            x = float(np.median([d[0] for d in detections]))
            y = float(np.median([d[1] for d in detections]))
            result.position = Point(x=x, y=y, z=self.detector.table_z + self.tape_height)
            self.get_logger().info(
                f'Tape on the spoon at ({x:.3f}, {y:.3f}), '
                f'{math.hypot(x - rough[0], y - rough[1]) * 100:.1f} cm from the middle of the '
                f'shaker, in {len(detections)} of {images} images')
        else:
            self.get_logger().warn(
                f'No tape on the spoon seen near ({rough[0]:.3f}, {rough[1]:.3f}) (in '
                f'{len(detections)} of {images} images). If it is there, check the tape range '
                'with hsv_tuner and tape_min_area')
        p = result.position
        self.event('refine', rough=rough, found=result.found, label=TAPE_LABEL,
                   position=(p.x, p.y, p.z), bead_height=math.nan, detections=len(detections),
                   images=images)
        goal_handle.succeed()
        return result

    def event(self, kind, **fields):
        """Publish one event for run_logger. Never lets a failure stop the node."""
        try:
            self.events_pub.publish(String(data=event_line(kind, **fields)))
        except Exception as error:
            self.get_logger().warn(f'Could not publish a {kind} event: {error}',
                                   throttle_duration_sec=10.0)

    def snapshot_callback(self, request, response):
        """Save the next usable image, its depth and the camera pose, for offline tuning."""
        self.want_snapshot = True
        response.success = True
        response.message = f'The next usable image will be saved in {self.snapshot_dir}'
        return response

    def save_snapshot(self, bgr, depth, pose, found):
        name = os.path.join(self.snapshot_dir, time.strftime('vision_snapshot_%H%M%S.npz'))
        np.savez_compressed(
            name, bgr=bgr, depth=depth if depth is not None else np.zeros(0),
            origin=pose[0], rotation=pose[1], intrinsics=np.array(self.intrinsics, float),
            table_box=np.array(self.detector.table_box or (), float))
        self.get_logger().info(f'Saved {name}; found {found}')

    def clear_callback(self, request, response):
        with self.lock:
            self.sweep = []
        self.reset_table()
        response.success = True
        response.message = 'Cleared all sweep detections and the table height'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # let callbacks that are still running finish before the node goes away,
        # or they fail with "cannot use Destroyable because destruction was requested"
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
