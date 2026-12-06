"""Planner: sweep the table, find the cups and the shaker, then run a recipe.

What happens, in order:
  1. Sweep. The wrist camera stops over a grid of points covering the table,
     looking straight down. At each stop its images go to the vision node.
  2. Locate. We ask the vision node where every cup and the shaker are.
  3. Recipe. For each color in the chosen recipe we pick that cup up by its
     lip, carry it in a straight line to the shaker, pour, and put it back.

The tool points straight down the whole time. Pouring is the only exception.

This node decides where the arm goes. The execution node (arm_executor) does
the IK, the MoveIt planning and the moving: we send it one pose at a time and
watch the arm until it gets there.

Like lab 5, the node works through a queue of jobs one at a time.
"""
import math
from dataclasses import dataclass

import rclpy
import yaml
from cup_interfaces.msg import CupPositions
from cup_interfaces.srv import GetCupPositions
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from path_planning.moveit_check import MoveItCheck

# ---------------------------------------------------------------------------
# The table, in the base_link frame, in meters. Placeholders: measure these!
# ---------------------------------------------------------------------------
TABLE_CENTER = (0.0, 0.55)  # (x, y) of the middle of the area to search
TABLE_SIZE = (0.70, 0.40)   # (x length, y length) of the area to search
TABLE_Z = 0.0               # height of the table top

# ---------------------------------------------------------------------------
# The cups and the shaker. Placeholders: measure these!
# The vision node gives us the (x, y) of the middle of each one. The heights
# and widths come from here.
# ---------------------------------------------------------------------------
CUP_LIP_DIAMETER = 0.08  # across the top of a cup
CUP_HEIGHT = 0.10        # from the table to the lip
SHAKER_DIAMETER = 0.09   # across the top of the shaker
SHAKER_HEIGHT = 0.18     # from the table to the top of the shaker

# ---------------------------------------------------------------------------
# The sweep
# ---------------------------------------------------------------------------
SWEEP_HEIGHT = 0.50  # how high the camera is above the table while sweeping
# Neighbouring images share a strip this much wider than the widest thing on
# the table, so everything is whole in at least one image. It also covers the
# arm stopping a couple of centimeters off.
SWEEP_MARGIN = 0.03
SETTLE_SEC = 0.5     # wait this long after the arm stops before trusting the image
LOOK_SEC = 1.0       # then pass images to the vision node for this long

# RealSense D435i color camera field of view, from Intel's D400 datasheet.
# (The depth camera is wider, 87 x 58, so the color camera sets the spacing.)
COLOR_HFOV_DEG = 69.4    # across the long side of the image
COLOR_VFOV_DEG = 42.5    # across the short side of the image
FOV_TOLERANCE_DEG = 3.0  # Intel quotes +/- 3 degrees, so we plan for the narrow end

# ---------------------------------------------------------------------------
# Picking up and carrying a cup. Placeholders: measure these!
# ---------------------------------------------------------------------------
GRIPPER_LENGTH = 0.14   # fingertips are this far below wrist_3_link (from lab 5)
HOVER_CLEARANCE = 0.10  # fingertips stop this far above a lip before coming down
GRASP_DEPTH = 0.02      # how far below the lip the fingertips go
CARRY_LIFT = 0.15       # how far the cup is lifted for the carry: its lip must clear the shaker
POUR_STANDOFF = 0.10    # the middle of the cup stops this far from the middle of the shaker
# Which way the fingers close when the tool points down and has not been
# turned, as an angle from the base_link x axis. Check this on the gripper.
FINGER_ANGLE_AT_ZERO_YAW = 0.0
LINE_STEP = 0.05        # a straight line is sent to the executor as stops this far apart

# ---------------------------------------------------------------------------
# Knowing when a move is done. The execution node does not report back, so we
# watch where the wrist is.
# ---------------------------------------------------------------------------
# The executor plans to within 0.01 rad per joint, which can add up to a
# couple of centimeters at the wrist, so this cannot be much tighter.
ARRIVE_TOLERANCE = 0.03   # meters from the target
STOPPED_SPEED = 0.01      # rad/s, every joint slower than this means stopped
MOVE_TIMEOUT_SEC = 30.0   # give up on a move after this long

# ---------------------------------------------------------------------------
# Names shared with the other nodes
# ---------------------------------------------------------------------------
BASE_FRAME = 'base_link'
WRIST_FRAME = 'wrist_3_link'
CAMERA_FRAME = 'camera_depth_optical_frame'  # broadcast by bringup.launch.py

CAMERA_IMAGE_TOPIC = '/camera/camera/color/image_raw'  # from the RealSense driver
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'                 # to the vision node
CUP_SERVICE = '/get_cup_positions'                     # served by the vision node
GOTO_POSE_TOPIC = '/bartender/goto_pose'               # to the execution node
OPEN_GRIPPER_SERVICE = '/bartender/open_gripper'       # served by the execution node
CLOSE_GRIPPER_SERVICE = '/bartender/close_gripper'

# The cup colors are whatever fields CupPositions.msg has.
COLORS = list(CupPositions.get_fields_and_field_types())


# ---------------------------------------------------------------------------
# Jobs
# ---------------------------------------------------------------------------
@dataclass
class Move:
    """Put wrist_3_link at (x, y, z) with the tool pointing straight down."""

    x: float
    y: float
    z: float
    label: str
    yaw: float = 0.0        # turn about vertical, the tool still points straight down
    optional: bool = False  # True: if we can't get there, skip it and carry on


@dataclass
class Look:
    """Hold still and pass camera images to the vision node."""


@dataclass
class Locate:
    """Ask the vision node where the cups and the shaker are."""


@dataclass
class Ingredient:
    """Add one color to the shaker. Turned into the jobs below when its turn comes."""

    color: str
    amount: float  # 0 to 1, from the recipe


@dataclass
class Grip:
    """Open or close the gripper."""

    open: bool


@dataclass
class Pour:
    """Tip the held cup over the shaker. The only job that tilts the tool."""

    color: str
    amount: float
    toward: float  # direction from the cup to the shaker, radians in base_link


class NoPath(Exception):
    """MoveIt could not solve the moves for a way of holding a cup."""


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def load_recipe(path, name):
    """Return {color: amount} for the recipe called `name` in the YAML file."""
    with open(path, encoding='utf-8') as f:
        recipes = {str(r['name']): r['amount'] for r in yaml.safe_load(f)['recipes']}
    if name not in recipes:
        raise ValueError(f'No recipe named {name!r} in {path}, choices are {sorted(recipes)}')

    for color, amount in recipes[name].items():
        if color not in COLORS:
            raise ValueError(f'Recipe {name!r} uses {color!r}, but the cup colors are {COLORS}')
        if not 0.0 <= amount <= 1.0:
            raise ValueError(f'Recipe {name!r} has {color}: {amount}, amounts must be 0 to 1')
    return recipes[name]


def seen(position):
    """Return whether the vision node found this object (NaN means it did not)."""
    return not any(math.isnan(v) for v in (position.x, position.y, position.z))


def tool_down_quat(yaw=0.0):
    """Return (x, y, z, w) for the tool pointing straight down, turned by yaw about vertical.

    With yaw = 0 this is (0, 1, 0, 0), the default from lab 5.
    """
    return (-math.sin(yaw / 2.0), math.cos(yaw / 2.0), 0.0, 0.0)


TOOL_DOWN_ROTATION = Rotation.from_quat(tool_down_quat())


def sweep_stops(length, seen_length, shared):
    """Return evenly spaced camera stops along one side of the table, from its edge.

    One image covers `seen_length` of that side. The first and last images sit
    flush with the table edges, and neighbours share at least `shared` meters.
    """
    if length <= seen_length:
        return [length / 2.0]
    if seen_length <= shared:
        raise ValueError(f'One image covers {seen_length:.2f} m but neighbours must share '
                         f'{shared:.2f} m. Raise SWEEP_HEIGHT.')
    count = math.ceil((length - seen_length) / (seen_length - shared)) + 1
    step = (length - seen_length) / (count - 1)
    return [seen_length / 2.0 + i * step for i in range(count)]


def line_points(start, end):
    """Return points from start to end, at most LINE_STEP apart, without start itself."""
    count = max(1, math.ceil(math.dist(start, end) / LINE_STEP))
    return [tuple(a + (b - a) * i / count for a, b in zip(start, end))
            for i in range(1, count + 1)]


class Planner(Node):
    def __init__(self):
        super().__init__('planner')

        self.declare_parameter('recipe', 'A')
        self.declare_parameter('recipes_file', '')
        recipe_name = self.get_parameter('recipe').value
        self.recipe = load_recipe(self.get_parameter('recipes_file').value, recipe_name)
        self.get_logger().info(f'Making recipe {recipe_name}: {self.recipe}')

        self.joint_state = None
        self.cups = {}      # color -> Vector3, only the cups that were seen
        self.shaker = None  # Vector3

        # Read from the wrist -> camera transform once it shows up
        self.camera_offset = None            # wrist to lens, in base_link, tool down
        self.image_long_side_along_x = True  # how the image sits over the table

        self.job_queue = []
        self.started = False
        self.current = None     # the Move or Look we are in the middle of
        self.deadline = None    # when to give up on the current Move
        self.look_from = None   # images are passed on between these two times
        self.look_until = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_subscription(
            Image, CAMERA_IMAGE_TOPIC, self.image_callback, qos_profile_sensor_data)
        self.sweep_image_pub = self.create_publisher(Image, SWEEP_IMAGE_TOPIC, 10)
        self.goto_pub = self.create_publisher(PoseStamped, GOTO_POSE_TOPIC, 1)

        self.cup_cli = self.create_client(GetCupPositions, CUP_SERVICE)
        self.open_cli = self.create_client(Trigger, OPEN_GRIPPER_SERVICE)
        self.close_cli = self.create_client(Trigger, CLOSE_GRIPPER_SERVICE)

        self.moveit = MoveItCheck()  # waits here until MoveIt is up

        # starts us off, then checks on whichever Move or Look is in progress
        self.create_timer(0.1, self._tick)

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------
    def joint_state_callback(self, msg):
        self.joint_state = msg

    def image_callback(self, msg):
        # The header is left alone, so the vision node can still look up where
        # the camera was when this image was taken.
        if not isinstance(self.current, Look):
            return
        if self.look_from <= self.get_clock().now() <= self.look_until:
            self.sweep_image_pub.publish(msg)

    def _tick(self):
        if not self.started:
            if self._ready():
                self.started = True
                self.queue_sweep()
                self.execute_jobs()
        elif isinstance(self.current, Move):
            self._check_move()
        elif isinstance(self.current, Look):
            if self.get_clock().now() > self.look_until:
                self._finish_current()

    # -----------------------------------------------------------------------
    # Starting up
    # -----------------------------------------------------------------------
    def _ready(self):
        if self.joint_state is None:
            waiting_for = '/joint_states'
        elif self.goto_pub.get_subscription_count() == 0:
            # a pose published before the executor is listening would be lost
            waiting_for = 'the execution node'
        elif not self._read_camera_mount():
            waiting_for = f'the {WRIST_FRAME} -> {CAMERA_FRAME} transform'
        else:
            return True
        self.get_logger().info(f'Waiting for {waiting_for}...', throttle_duration_sec=2.0)
        return False

    def _read_camera_mount(self):
        """Work out where the camera sits when the tool points down. False if unknown."""
        try:
            tf = self.tf_buffer.lookup_transform(WRIST_FRAME, CAMERA_FRAME, Time())
        except TransformException:
            return False

        t, q = tf.transform.translation, tf.transform.rotation
        self.camera_offset = TOOL_DOWN_ROTATION.apply([t.x, t.y, t.z])

        # which way the long side of the image (the camera's x axis) runs over the table
        wrist_to_camera = Rotation.from_quat([q.x, q.y, q.z, q.w])
        image_x = (TOOL_DOWN_ROTATION * wrist_to_camera).apply([1.0, 0.0, 0.0])
        self.image_long_side_along_x = abs(image_x[0]) >= abs(image_x[1])
        return True

    # -----------------------------------------------------------------------
    # Filling the job queue
    # -----------------------------------------------------------------------
    def queue_sweep(self):
        """Queue a back-and-forth pass of camera stops that covers the table."""
        # How much one image covers. This is measured at the tops of the tallest
        # things on the table, not at the table: the tops are closer to the
        # camera, so less of them fits in an image.
        distance = SWEEP_HEIGHT - max(CUP_HEIGHT, SHAKER_HEIGHT)
        long_side = 2.0 * distance * math.tan(
            math.radians(COLOR_HFOV_DEG - FOV_TOLERANCE_DEG) / 2.0)
        short_side = 2.0 * distance * math.tan(
            math.radians(COLOR_VFOV_DEG - FOV_TOLERANCE_DEG) / 2.0)
        if self.image_long_side_along_x:
            seen_x, seen_y = long_side, short_side
        else:
            seen_x, seen_y = short_side, long_side

        # Neighbouring images share a strip wider than anything on the table, so
        # a cup cut off by the edge of one image is whole in the next.
        shared = max(CUP_LIP_DIAMETER, SHAKER_DIAMETER) + SWEEP_MARGIN
        x_edge = TABLE_CENTER[0] - TABLE_SIZE[0] / 2.0
        y_edge = TABLE_CENTER[1] - TABLE_SIZE[1] / 2.0
        xs = [x_edge + stop for stop in sweep_stops(TABLE_SIZE[0], seen_x, shared)]
        ys = [y_edge + stop for stop in sweep_stops(TABLE_SIZE[1], seen_y, shared)]
        self.get_logger().info(f'Sweeping the table in {len(xs) * len(ys)} stops')

        # these are where the camera should be, so shift over to the wrist
        wz = TABLE_Z + SWEEP_HEIGHT - self.camera_offset[2]
        for row, y in enumerate(ys):
            for x in (xs if row % 2 == 0 else reversed(xs)):  # turn around after each pass
                wx = x - self.camera_offset[0]
                wy = y - self.camera_offset[1]
                # a stop out of reach just means a gap in what we saw, so keep going
                self.job_queue.append(Move(wx, wy, wz, f'sweep stop ({x:.2f}, {y:.2f})',
                                           optional=True))
                self.job_queue.append(Look())
        self.job_queue.append(Locate())

    def queue_recipe(self):
        if self.shaker is None:
            self.get_logger().error('The shaker was not found, nowhere to pour')
            return
        for color, amount in self.recipe.items():
            if amount <= 0.0:
                continue
            if color not in self.cups:
                self.get_logger().warn(f'Recipe wants {color} but that cup was not found')
                continue
            self.job_queue.append(Ingredient(color, amount))

    def plan_ingredient(self, color, amount, far):
        """Return the jobs that add one color, holding the cup by its far or near lip.

        Picture a ray on the table from the shaker through the middle of the
        cup. It crosses the lip on the side facing the shaker (the near lip)
        and on the side facing away (the far lip). The gripper holds the cup
        at one of those two points, one finger inside and one outside.

        Raises NoPath if MoveIt cannot solve the moves. Nothing moves in here.
        """
        cup, shaker = self.cups[color], self.shaker
        side = 'far' if far else 'near'
        name = f'the {color} cup'

        # the ray from the shaker to the cup
        dx, dy = cup.x - shaker.x, cup.y - shaker.y
        distance = math.hypot(dx, dy)
        if distance == 0.0:
            raise NoPath(f'The {color} cup is in the same place as the shaker')
        dx, dy = dx / distance, dy / distance
        ray_angle = math.atan2(dy, dx)

        # Where the gripper is, along the ray from the middle of the cup. The
        # cup is carried along the ray until its middle is POUR_STANDOFF from
        # the shaker.
        along = CUP_LIP_DIAMETER / 2.0 if far else -CUP_LIP_DIAMETER / 2.0
        pick_x, pick_y = cup.x + along * dx, cup.y + along * dy
        pour_x = shaker.x + (POUR_STANDOFF + along) * dx
        pour_y = shaker.y + (POUR_STANDOFF + along) * dy

        # Turn the tool so the fingers close along the ray. The two fingers are
        # interchangeable, so of the two turns that work this takes the smaller.
        yaw = (ray_angle - FINGER_ANGLE_AT_ZERO_YAW + math.pi / 2.0) % math.pi - math.pi / 2.0
        quat = tool_down_quat(yaw)

        # heights of wrist_3_link
        grasp_z = TABLE_Z + CUP_HEIGHT - GRASP_DEPTH + GRIPPER_LENGTH
        hover_z = TABLE_Z + CUP_HEIGHT + HOVER_CLEARANCE + GRIPPER_LENGTH
        carry_z = grasp_z + CARRY_LIFT

        above = (pick_x, pick_y, hover_z)      # over the lip, about to come down
        hold = (pick_x, pick_y, grasp_z)       # fingers around the lip
        lifted = (pick_x, pick_y, carry_z)     # cup off the table
        at_shaker = (pour_x, pour_y, carry_z)

        # Can MoveIt get above the lip, and from there follow straight lines
        # down, up and across to the shaker with the tool vertical all the way?
        start = self.moveit.compute_ik(self.joint_state, *above, quat)
        if start is None:
            raise NoPath(f'Cannot reach above the {side} lip of {name}')
        solved = self.moveit.straight_line_fraction(start, [hold, lifted, at_shaker], quat)
        if solved < 0.999:
            raise NoPath(f'Only {solved:.0%} of the straight-line carry of {name} '
                         f'by its {side} lip can be solved')

        def line(start, end, label):
            return [Move(*point, label, yaw=yaw) for point in line_points(start, end)]

        return [
            # pick it up
            Grip(open=True),
            Move(*above, f'above the {side} lip of {name}', yaw=yaw),
            *line(above, hold, f'the {side} lip of {name}'),
            Grip(open=False),
            *line(hold, lifted, f'lift {name}'),
            # carry it along the ray to the shaker and pour
            *line(lifted, at_shaker, f'carry {name} to the shaker'),
            Pour(color, amount, toward=ray_angle + math.pi),
            # put it back where it was
            *line(at_shaker, lifted, f'carry {name} back'),
            *line(lifted, hold, f'set {name} down'),
            Grip(open=True),
            *line(hold, above, f'let go of {name}'),
        ]

    # -----------------------------------------------------------------------
    # Working through the job queue
    # -----------------------------------------------------------------------
    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info('No jobs left, shutting down.')
            rclpy.shutdown()
            return

        job = self.job_queue.pop(0)
        if isinstance(job, Move):
            self._move(job)
        elif isinstance(job, Look):
            self._look(job)
        elif isinstance(job, Locate):
            self._locate()
        elif isinstance(job, Ingredient):
            self._start_ingredient(job)
        elif isinstance(job, Grip):
            self._grip(job)
        elif isinstance(job, Pour):
            self._pour(job)

    def _finish_current(self):
        self.current = None
        self.execute_jobs()

    def _give_up(self, reason):
        self.get_logger().error(f'{reason}, giving up')
        rclpy.shutdown()

    # ---- Move --------------------------------------------------------------
    def _move(self, job):
        self.get_logger().info(f'Moving to {job.label}')

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(job.x)
        pose.pose.position.y = float(job.y)
        pose.pose.position.z = float(job.z)
        quat = pose.pose.orientation
        quat.x, quat.y, quat.z, quat.w = tool_down_quat(job.yaw)
        self.goto_pub.publish(pose)

        self.current = job
        self.deadline = self.get_clock().now() + Duration(seconds=MOVE_TIMEOUT_SEC)
        # _tick calls _check_move from here on

    def _check_move(self):
        job = self.current
        if self._arm_stopped() and self._distance_to(job) < ARRIVE_TOLERANCE:
            self._finish_current()
            return
        if self.get_clock().now() < self.deadline:
            return

        # Out of time. The executor found no IK solution or no path (see its log).
        if not job.optional:
            self._give_up(f'Could not reach {job.label}')
            return
        self.get_logger().warn(f'Could not reach {job.label}, skipping it')
        # the Look that follows would only show the previous stop again
        if self.job_queue and isinstance(self.job_queue[0], Look):
            self.job_queue.pop(0)
        self._finish_current()

    def _arm_stopped(self):
        return all(abs(v) < STOPPED_SPEED for v in self.joint_state.velocity)

    def _distance_to(self, job):
        """Return how far wrist_3_link is from the job's target right now."""
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, WRIST_FRAME, Time())
        except TransformException:
            return math.inf
        t = tf.transform.translation
        return math.dist((t.x, t.y, t.z), (job.x, job.y, job.z))

    # ---- Look --------------------------------------------------------------
    def _look(self, job):
        self.look_from = self.get_clock().now() + Duration(seconds=SETTLE_SEC)
        self.look_until = self.look_from + Duration(seconds=LOOK_SEC)
        self.current = job
        # _tick moves on once look_until has passed

    # ---- Locate ------------------------------------------------------------
    def _locate(self):
        if not self.cup_cli.wait_for_service(timeout_sec=5.0):
            self._give_up(f'{CUP_SERVICE} is not available, is the vision node up?')
            return
        future = self.cup_cli.call_async(GetCupPositions.Request())
        future.add_done_callback(self._on_located)

    def _on_located(self, future):
        response = future.result()

        for color in COLORS:
            position = getattr(response.cups, color)
            if seen(position):
                self.cups[color] = position
                self.get_logger().info(f'{color} cup at ({position.x:.3f}, {position.y:.3f})')
            else:
                self.get_logger().warn(f'{color} cup was not found')

        if seen(response.shaker):
            self.shaker = response.shaker
            self.get_logger().info(f'Shaker at ({self.shaker.x:.3f}, {self.shaker.y:.3f})')
        else:
            self.get_logger().warn('Shaker was not found')

        self.queue_recipe()
        self.execute_jobs()

    # ---- Ingredient --------------------------------------------------------
    def _start_ingredient(self, job):
        # Holding the far lip is what we want: the cup then pours inward, into
        # the shaker. If MoveIt cannot solve that, hold the near lip instead.
        try:
            jobs = self.plan_ingredient(job.color, job.amount, far=True)
        except NoPath as error:
            self.get_logger().warn(f'{error}. Trying the near lip instead')
            try:
                jobs = self.plan_ingredient(job.color, job.amount, far=False)
            except NoPath as error:
                self.get_logger().error(f'{error}. Leaving {job.color} out')
                jobs = []

        self.job_queue = jobs + self.job_queue
        self.execute_jobs()

    # ---- Grip --------------------------------------------------------------
    def _grip(self, job):
        client = self.open_cli if job.open else self.close_cli
        if not client.wait_for_service(timeout_sec=5.0):
            self._give_up('The gripper services are not available, is the execution node up?')
            return
        client.call_async(Trigger.Request()).add_done_callback(self._on_gripped)

    def _on_gripped(self, future):
        if not future.result().success:
            self._give_up('The gripper did not respond')
            return
        self.execute_jobs()

    # ---- Pour --------------------------------------------------------------
    def _pour(self, job):
        # TODO: tilt the cup toward the shaker (the direction job.toward), hold
        # it there for a time that depends on job.amount, then bring the tool
        # back to vertical before the next Move. This is the only place the
        # tool leaves vertical.
        self.get_logger().warn(
            f'Pouring is not written yet, skipping {job.amount:.2f} of {job.color}')
        self.execute_jobs()


def main(args=None):
    rclpy.init(args=args)
    node = Planner()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == '__main__':
    main()
