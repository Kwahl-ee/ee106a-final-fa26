"""Planner: sweep the table, find the cups and the shaker, then run a recipe.

What happens, in order:
  1. Sweep. The wrist camera makes one pass over the table from left to right,
     looking straight down, high enough that the pass takes in the whole table.
  2. Find. We ask the vision node roughly where everything on the table is.
  3. Refine. The camera goes straight above each of those places in turn. Each
     time it gets there we tell the vision node, which answers with what is
     there (a cup of some color, or the shaker) and exactly where it is.
  4. Recipe. For each color in the chosen recipe we pick that cup up by its
     lip, carry it in a straight line to the shaker, pour, and put it back.

Camera images are passed on to the vision node all the way through 1 to 3.

The tool points straight down the whole time. Pouring is the only exception.

This node decides where the arm goes. The execution node (arm_executor) does
the IK, the MoveIt planning and the moving: we send it one pose at a time and
it tells us when the arm has arrived. The vision node does all the looking:
we only choose where the camera goes and pass its images on.

Like lab 5, the node works through a queue of jobs one at a time.
"""
import math
from dataclasses import dataclass

import rclpy
import yaml
from bartender_interfaces.action import GoToPose
from cup_interfaces.action import FindCups, RefineCup
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from path_planning.moveit_check import MoveItCheck

# ---------------------------------------------------------------------------
# The table, in the base_link frame, in meters. Placeholders: measure these!
# The sweep runs along x, from the low-x edge to the high-x edge.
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
# Looking at the table. How high the sweep runs and where it stops are worked
# out from the table size and the camera's intrinsics, not set here.
# ---------------------------------------------------------------------------
# Slack for the arm stopping up to a centimeter off and the camera mount being
# a little out. The sweep takes in the table plus this much on every side, and
# neighbouring images share a strip this much wider than the widest thing on
# the table, so everything is whole in at least one image.
SWEEP_MARGIN = 0.03
LOOK_SEC = 1.0        # hold still this long at each sweep stop
REFINE_HEIGHT = 0.40  # how high the camera is above the table for the closer look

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
# Names shared with the other nodes
# ---------------------------------------------------------------------------
BASE_FRAME = 'base_link'
WRIST_FRAME = 'wrist_3_link'
CAMERA_FRAME = 'camera_depth_optical_frame'  # broadcast by bringup.launch.py

CAMERA_IMAGE_TOPIC = '/camera/camera/color/image_raw'   # from the RealSense driver
CAMERA_INFO_TOPIC = '/camera/camera/color/camera_info'  # its intrinsics
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'                  # to the vision node
FIND_CUPS_ACTION = '/find_cups'                         # served by the vision node
REFINE_CUP_ACTION = '/refine_cup'
GOTO_POSE_ACTION = '/bartender/goto_pose'               # served by the execution node
OPEN_GRIPPER_SERVICE = '/bartender/open_gripper'
CLOSE_GRIPPER_SERVICE = '/bartender/close_gripper'

# What the vision node calls the shaker. Any other label is a cup color.
SHAKER_LABEL = 'shaker'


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
    """Hold still for a moment so the vision node gets sharp images from here."""


@dataclass
class Find:
    """Ask the vision node roughly where everything on the table is."""


@dataclass
class Refine:
    """Tell the vision node the camera is now above (x, y) and get what is there."""

    x: float
    y: float


@dataclass
class StartRecipe:
    """The looking is over: queue an Ingredient for each color in the recipe."""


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
        if not 0.0 <= amount <= 1.0:
            raise ValueError(f'Recipe {name!r} has {color}: {amount}, amounts must be 0 to 1')
    return recipes[name]


def tool_down_quat(yaw=0.0):
    """Return (x, y, z, w) for the tool pointing straight down, turned by yaw about vertical.

    With yaw = 0 this is (0, 1, 0, 0), the default from lab 5.
    """
    return (-math.sin(yaw / 2.0), math.cos(yaw / 2.0), 0.0, 0.0)


def sweep_stops(length, seen_length, shared):
    """Return evenly spaced camera stops along one side of the table, from its edge.

    One image covers `seen_length` of that side. The first and last images sit
    flush with the table edges, and neighbours share at least `shared` meters.
    """
    if length <= seen_length:
        return [length / 2.0]
    if seen_length <= shared:
        raise ValueError(f'One image covers {seen_length:.2f} m along the sweep but '
                         f'neighbours must share {shared:.2f} m')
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
        self.camera_info = None
        self.cups = {}      # color -> Point, as the vision node refined them
        self.shaker = None  # Point

        # Worked out from the camera's intrinsics and its mount, once both are known
        self.sweep_yaw = 0.0       # tool turn that lays the image's long side across the sweep
        self.camera_mount = None   # (x, y, z) of the lens in the wrist_3_link frame
        self.tan_across = None     # tan of half the field of view across the sweep
        self.tan_along = None      # and along it
        self.sweep_end = None      # (x, y) of the camera at the last sweep stop

        self.job_queue = []
        self.started = False
        self.current = None     # the job we are in the middle of, if it needs remembering
        self.look_until = None  # when the current Look is over
        self.streaming = False  # True while camera images are passed on to the vision node

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_subscription(
            CameraInfo, CAMERA_INFO_TOPIC, self.camera_info_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, CAMERA_IMAGE_TOPIC, self.image_callback, qos_profile_sensor_data)
        self.sweep_image_pub = self.create_publisher(Image, SWEEP_IMAGE_TOPIC, 10)

        self.goto_cli = ActionClient(self, GoToPose, GOTO_POSE_ACTION)
        self.find_cli = ActionClient(self, FindCups, FIND_CUPS_ACTION)
        self.refine_cli = ActionClient(self, RefineCup, REFINE_CUP_ACTION)
        self.open_cli = self.create_client(Trigger, OPEN_GRIPPER_SERVICE)
        self.close_cli = self.create_client(Trigger, CLOSE_GRIPPER_SERVICE)

        self.moveit = MoveItCheck()  # waits here until MoveIt is up

        # starts us off, then ends each Look when its time is up
        self.create_timer(0.1, self._tick)

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------
    def joint_state_callback(self, msg):
        self.joint_state = msg

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def image_callback(self, msg):
        # The header is left alone, so the vision node can still look up where
        # the camera was when this image was taken.
        if self.streaming:
            self.sweep_image_pub.publish(msg)

    def _tick(self):
        if not self.started:
            if self._ready():
                self.started = True
                self.queue_sweep()
                self.execute_jobs()
        elif isinstance(self.current, Look):
            if self.get_clock().now() > self.look_until:
                self._finish_current()

    # -----------------------------------------------------------------------
    # Starting up
    # -----------------------------------------------------------------------
    def _ready(self):
        if self.joint_state is None:
            waiting_for = '/joint_states'
        elif not self.goto_cli.server_is_ready():
            waiting_for = 'the execution node'
        elif self.camera_info is None:
            waiting_for = CAMERA_INFO_TOPIC
        elif not self._read_camera():
            waiting_for = f'the {WRIST_FRAME} -> {CAMERA_FRAME} transform'
        else:
            return True
        self.get_logger().info(f'Waiting for {waiting_for}...', throttle_duration_sec=2.0)
        return False

    def _read_camera(self):
        """Work out how the camera sees the table. False if its mount is not in TF yet."""
        try:
            tf = self.tf_buffer.lookup_transform(WRIST_FRAME, CAMERA_FRAME, Time())
        except TransformException:
            return False
        t, q = tf.transform.translation, tf.transform.rotation

        # Half the field of view each way, as a tangent, from the intrinsics
        # matrix K. The image center (cx, cy) is rarely dead center, so take
        # the narrower half: what we plan for is then seen on both sides.
        info = self.camera_info
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        tan_x = min(cx, info.width - cx) / fx
        tan_y = min(cy, info.height - cy) / fy

        # Does the image's x axis run along the sweep when the tool is not turned?
        wrist_to_camera = Rotation.from_quat([q.x, q.y, q.z, q.w])
        image_x = (Rotation.from_quat(tool_down_quat()) * wrist_to_camera).apply([1.0, 0.0, 0.0])
        image_x_along_sweep = abs(image_x[0]) >= abs(image_x[1])

        # The wider side of the image should lie across the sweep: the camera
        # can then be lower and still take in the table. Turn the tool a
        # quarter turn if it does not already.
        wider_is_x = tan_x >= tan_y
        self.sweep_yaw = math.pi / 2.0 if wider_is_x == image_x_along_sweep else 0.0
        self.tan_across, self.tan_along = max(tan_x, tan_y), min(tan_x, tan_y)
        self.camera_mount = (t.x, t.y, t.z)
        return True

    # -----------------------------------------------------------------------
    # Filling the job queue
    # -----------------------------------------------------------------------
    def queue_sweep(self):
        """Queue one pass of camera stops along x that takes in the whole table."""
        # How far the lens has to be from the tops of the tallest things for
        # one image to span the table from front to back. Measured at the
        # tops, not at the table: they are closer to the camera, so less of
        # them fits in an image.
        distance = (TABLE_SIZE[1] + 2.0 * SWEEP_MARGIN) / (2.0 * self.tan_across)
        camera_z = TABLE_Z + max(CUP_HEIGHT, SHAKER_HEIGHT) + distance

        # Where to stop along the way. Neighbouring images share a strip wider
        # than anything on the table, so a cup cut off by the edge of one
        # image is whole in the next.
        seen = 2.0 * distance * self.tan_along
        shared = max(CUP_LIP_DIAMETER, SHAKER_DIAMETER) + SWEEP_MARGIN
        length = TABLE_SIZE[0] + 2.0 * SWEEP_MARGIN
        x_start = TABLE_CENTER[0] - length / 2.0
        xs = [x_start + stop for stop in sweep_stops(length, seen, shared)]
        y = TABLE_CENTER[1]
        self.get_logger().info(
            f'Sweeping in {len(xs)} stops with the camera {camera_z - TABLE_Z:.2f} m up')

        self.streaming = True
        for x in xs:
            # a stop out of reach just means a gap in what we saw, so keep going
            self.job_queue.append(self._camera_move(
                x, y, camera_z, self.sweep_yaw, f'sweep stop x = {x:.2f}'))
            self.job_queue.append(Look())
        self.job_queue.append(Find())
        self.sweep_end = (xs[-1], y)

    def queue_refine(self, positions):
        """Queue a closer look at each rough (x, y), nearest first from where we are."""
        # Where the camera sits from the wrist, seen from above, tool not turned
        mount_x, mount_y, _ = Rotation.from_quat(tool_down_quat()).apply(self.camera_mount)
        mount_angle = math.atan2(mount_y, mount_x)

        here = self.sweep_end
        left = list(positions)
        while left:
            here = min(left, key=lambda place: math.dist(place, here))
            left.remove(here)
            x, y = here
            # Turn the tool so the camera is on the far side of the wrist from
            # the robot. The arm then reaches less far to look at something
            # than it will to pick it up.
            yaw = math.atan2(y, x) - mount_angle
            yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
            self.job_queue.append(self._camera_move(
                x, y, TABLE_Z + REFINE_HEIGHT, yaw, f'above the thing at ({x:.2f}, {y:.2f})'))
            self.job_queue.append(Refine(x, y))
        self.job_queue.append(StartRecipe())

    def _camera_move(self, x, y, z, yaw, label):
        """Return the Move that puts the camera lens at (x, y, z), looking straight down."""
        dx, dy, dz = Rotation.from_quat(tool_down_quat(yaw)).apply(self.camera_mount)
        return Move(x - dx, y - dy, z - dz, label, yaw=yaw, optional=True)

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
        elif isinstance(job, Find):
            self._find()
        elif isinstance(job, Refine):
            self._refine(job)
        elif isinstance(job, StartRecipe):
            self._start_recipe()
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

    def _send_goal(self, client, name, goal, on_done, on_refused):
        """Send an action goal. Calls on_done(result) at the end, or on_refused()."""
        if not client.wait_for_server(timeout_sec=5.0):
            self._give_up(f'{name} is not available')
            return

        def accepted(future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                on_refused()
                return
            goal_handle.get_result_async().add_done_callback(
                lambda result_future: on_done(result_future.result().result))

        client.send_goal_async(goal).add_done_callback(accepted)

    # ---- Move --------------------------------------------------------------
    def _move(self, job):
        self.get_logger().info(f'Moving to {job.label}')

        goal = GoToPose.Goal()
        goal.pose.header.frame_id = BASE_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        position = goal.pose.pose.position
        position.x, position.y, position.z = float(job.x), float(job.y), float(job.z)
        quat = goal.pose.pose.orientation
        quat.x, quat.y, quat.z, quat.w = tool_down_quat(job.yaw)

        self.current = job
        self._send_goal(
            self.goto_cli, GOTO_POSE_ACTION, goal, self._on_moved,
            lambda: self._move_failed('the execution node turned the goal down'))

    def _on_moved(self, result):
        # the execution node only reports success once the wrist is within 1 cm
        if result.success:
            self._finish_current()
        else:
            self._move_failed(result.message)

    def _move_failed(self, why):
        job = self.current
        if not job.optional:
            self._give_up(f'Could not reach {job.label} ({why})')
            return
        self.get_logger().warn(f'Could not reach {job.label} ({why}), skipping it')
        # the Look or Refine that follows only makes sense from there
        if self.job_queue and isinstance(self.job_queue[0], (Look, Refine)):
            self.job_queue.pop(0)
        self._finish_current()

    # ---- Look --------------------------------------------------------------
    def _look(self, job):
        self.current = job
        self.look_until = self.get_clock().now() + Duration(seconds=LOOK_SEC)
        # _tick moves on once look_until has passed

    # ---- Find --------------------------------------------------------------
    def _find(self):
        self._send_goal(
            self.find_cli, FIND_CUPS_ACTION, FindCups.Goal(), self._on_found,
            lambda: self._give_up('The vision node turned down the find request'))

    def _on_found(self, result):
        # the vision node may pick up things beside the table, which are not ours
        x_reach = TABLE_SIZE[0] / 2.0 + SWEEP_MARGIN
        y_reach = TABLE_SIZE[1] / 2.0 + SWEEP_MARGIN
        on_table = []
        for p in result.positions:
            if abs(p.x - TABLE_CENTER[0]) <= x_reach and abs(p.y - TABLE_CENTER[1]) <= y_reach:
                on_table.append((p.x, p.y))
            else:
                self.get_logger().warn(f'Ignoring ({p.x:.2f}, {p.y:.2f}), it is off the table')
        self.get_logger().info(f'{len(on_table)} things on the table to look at more closely')

        self.queue_refine(on_table)
        self.execute_jobs()

    # ---- Refine ------------------------------------------------------------
    def _refine(self, job):
        # the arm has just stopped with the camera straight above this place
        goal = RefineCup.Goal()
        goal.rough.x, goal.rough.y = float(job.x), float(job.y)

        self.current = job
        self._send_goal(
            self.refine_cli, REFINE_CUP_ACTION, goal, self._on_refined,
            lambda: self._give_up('The vision node turned down the refine request'))

    def _on_refined(self, result):
        job, p = self.current, result.position
        if not result.found:
            self.get_logger().warn(f'Nothing at ({job.x:.2f}, {job.y:.2f}) on the closer look')
        elif result.label == SHAKER_LABEL:
            self.shaker = p
            self.get_logger().info(f'Shaker at ({p.x:.3f}, {p.y:.3f})')
        elif result.label in self.cups:
            self.get_logger().warn(
                f'Another {result.label} cup at ({p.x:.3f}, {p.y:.3f}), keeping the first')
        else:
            self.cups[result.label] = p
            self.get_logger().info(f'{result.label} cup at ({p.x:.3f}, {p.y:.3f})')
        self._finish_current()

    # ---- StartRecipe -------------------------------------------------------
    def _start_recipe(self):
        self.streaming = False  # the vision node has everything it needs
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
