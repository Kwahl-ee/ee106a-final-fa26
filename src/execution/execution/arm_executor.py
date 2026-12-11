"""arm_executor: moves the UR7e's wrist_3_link to poses and opens or closes the gripper.

Serves /bartender/goto_pose (bartender_interfaces/GoToPose) and the
/bartender/open_gripper and /bartender/close_gripper services. See README.md.

A short move is planned as a straight line of the wrist (MoveIt's
compute_cartesian_path), which keeps a tool that starts and ends pointing down
pointing down the whole way, and turns a tilted cup evenly about its lip. A
long move, or one the straight line cannot be solved for, is planned in joint
space with RRTConnect.

A goal with `direct` set is run as a straight line in joint space instead: one
smooth move with every joint turning steadily from where it is to where it has
to be (see joint_path.py). It is checked against the planning scene first, and
if something is in the way the move is planned as above. A direct move between
two poses that differ only by a turn about the base turns the base joint alone,
which is how the planner sweeps the camera over the table. A direct move can
also be given poses to pass through without stopping, which is how the planner
swirls the shaker.
"""
import math
import threading
import time

import rclpy
from bartender_interfaces.action import GoToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from execution.ik import IKPlanner
from execution.joint_path import segment_lengths, states_to_check, timed_path

BASE_FRAME = 'base_link'
WRIST_FRAME = 'wrist_3_link'
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
ARM_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
              'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
PAN_JOINT = 'shoulder_pan_joint'
LIFT_JOINT = 'shoulder_lift_joint'
LIFT_RANGE = 2.4  # rad the shoulder may go forward of lift_back_limit_deg on a planned path
DIRECT_CHECK_STEP = 0.05  # a direct move is checked for collisions every this many radians
# Between two poses in a row of a move with via poses no joint should turn
# more than this (rad). More means the IK jumped to another way of reaching
# the pose (an elbow or wrist flip turns a joint by 2 rad or more), and the
# arm would flip over on the way. Not a limit of the arm: the path between
# the poses is still checked for collisions and timed within the joint speed
# limits. Was 0.5, which also refused honest moves: tipping the gripper up to
# level near a wrist singularity turns a wrist joint 0.76 rad in 15 degrees
VIA_MAX_STEP = 1.0
PLAN_TRIES = 3  # a planned path that swings the base past pan_limit_deg is planned again
# Seeds tried, in turn, when the IK answer has the base turned away from the
# goal: wrist_1 turned this much (rad) either way from the usual seed, which
# helps the IK find the answer on the arm's usual branch for a tool that
# lies level after pointing down.
IK_RETRY_WRIST_TURNS = (math.pi / 2.0, -math.pi / 2.0)
GRIPPER_SETTLE_SEC = 1.0  # the toggle service returns before the fingers finish moving
ARM_SETTLE_SEC = 2.0      # the controller can report done just before the arm stops


def _seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def _set_seconds(duration, seconds):
    duration.sec = int(seconds)
    duration.nanosec = int(round((seconds - int(seconds)) * 1e9))
    if duration.nanosec >= 1000000000:
        duration.sec, duration.nanosec = duration.sec + 1, duration.nanosec - 1000000000


def slow_down(joint_traj, scale, max_joint_speed):
    """Retime a JointTrajectory in place so it runs slower, and return it.

    If MoveIt timed it (the last point has a time), the whole trajectory is
    stretched by one factor: at least 1 / scale, and more if some joint would
    otherwise move faster than max_joint_speed (rad/s) between two points.
    Velocities and accelerations are shrunk to match, so it stays smooth.
    If it was not timed, each step gets the time its biggest joint change
    needs at max_joint_speed, and only positions are kept.
    """
    points = joint_traj.points
    if not points:
        return joint_traj
    changes = [0.0] + [max((abs(a - b) for a, b in zip(p.positions, q.positions)), default=0.0)
                       for q, p in zip(points, points[1:])]

    if _seconds(points[-1].time_from_start) > 0.0:
        times = [_seconds(p.time_from_start) for p in points]
        factor = 1.0 / scale
        for i in range(1, len(points)):
            dt = times[i] - times[i - 1]
            if changes[i] > 0.0:
                needed = changes[i] / max_joint_speed
                factor = max(factor, needed / dt if dt > 0.0 else math.inf)
        if math.isinf(factor):  # two points at the same time: fall back to untimed
            return slow_down_untimed(points, changes, max_joint_speed, joint_traj)
        for point, t in zip(points, times):
            _set_seconds(point.time_from_start, t * factor)
            point.velocities = [v / factor for v in point.velocities]
            point.accelerations = [a / factor / factor for a in point.accelerations]
        return joint_traj
    return slow_down_untimed(points, changes, max_joint_speed, joint_traj)


def slow_down_untimed(points, changes, max_joint_speed, joint_traj):
    elapsed = 0.0
    for point, change in zip(points, changes):
        elapsed += change / max_joint_speed
        _set_seconds(point.time_from_start, elapsed)
        point.velocities, point.accelerations = [], []
    if elapsed == 0.0:  # nothing to do, but the controller needs a time
        _set_seconds(points[-1].time_from_start, 0.1)
    return joint_traj


def arm_positions(joint_state):
    """Return the angles of ARM_JOINTS, in that order, from a JointState.

    None if one of them is not in it.
    """
    by_name = dict(zip(joint_state.name, joint_state.position))
    if any(name not in by_name for name in ARM_JOINTS):
        return None
    return [float(by_name[name]) for name in ARM_JOINTS]


def joint_line_trajectory(knots, max_speed, max_accel, pace=None):
    """Return the JointTrajectory that runs the arm through the knots as one smooth move.

    `pace` is each joint's share of the two limits, in the order of ARM_JOINTS
    (see timed_path).
    """
    times, positions, velocities = timed_path(knots, max_speed, max_accel, pace=pace)
    traj = JointTrajectory()
    traj.joint_names = list(ARM_JOINTS)
    for t, position, velocity in zip(times, positions, velocities):
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in position]
        point.velocities = [float(v) for v in velocity]
        _set_seconds(point.time_from_start, t)
        traj.points.append(point)
    return traj


class ArmExecutor(Node):
    """Moves the UR7e to poses and opens/closes the gripper.

    Poses are for wrist_3_link in base_link, same as the IK planner. The blocking
    methods (move_to_pose, open_gripper, close_gripper) must not
    be called from the thread that spins this node; main() spins it with a
    MultiThreadedExecutor so the callbacks below can call them.
    """

    def __init__(self):
        super().__init__('arm_executor')
        self.cb_group = ReentrantCallbackGroup()

        # /toggle_gripper only toggles, so we have to track the state ourselves
        self.declare_parameter('gripper_open_at_start', True)
        self.gripper_open = self.get_parameter('gripper_open_at_start').value

        # a /bartender/goto_pose goal succeeds once the wrist is this close, in meters
        self.declare_parameter('arrive_tolerance', 0.01)
        self.arrive_tolerance = self.get_parameter('arrive_tolerance').value

        # Moves no longer than this (in meters) are tried as a straight line first
        self.declare_parameter('straight_line_max', 0.25)
        self.straight_line_max = self.get_parameter('straight_line_max').value
        # Straight lines run at this fraction of the speed MoveIt timed them for,
        # and no joint faster than max_joint_speed (rad/s)
        self.declare_parameter('straight_line_speed', 0.6)
        self.straight_line_speed = self.get_parameter('straight_line_speed').value
        self.declare_parameter('max_joint_speed', 1.2)
        self.max_joint_speed = self.get_parameter('max_joint_speed').value
        # Direct moves (straight lines in joint space): no joint speeds up harder
        # than this (rad/s^2), and a move that would turn a joint other than the
        # base further than direct_max_turn (rad) is planned the usual way
        # instead, since that is the arm flipping over to another way of
        # reaching the pose. The base may turn up to half a turn.
        self.declare_parameter('max_joint_accel', 3.0)
        self.max_joint_accel = self.get_parameter('max_joint_accel').value
        self.declare_parameter('direct_max_turn', 2.0)
        self.direct_max_turn = self.get_parameter('direct_max_turn').value
        # A goal may ask for its own top speed and acceleration, up to these
        # An IK answer whose base joint is further than this (rad) from facing
        # the goal is the arm reaching back over its own shoulder: getting
        # there swings the arm most of a turn round the robot. Such answers
        # are refused. Facing the goal is the base turned so the wrist points
        # at it; the wrist's sideways offset makes the real answer differ by
        # up to about 0.7 rad, the flipped one by about 2.4 or more.
        self.declare_parameter('ik_max_base_off', 1.2)
        self.ik_max_base_off = self.get_parameter('ik_max_base_off').value
        # The base joint stays within pan_limit_deg of pan_front_deg, so the
        # arm works over the table in front of it and never swings round to
        # the back. pan_front_deg is shoulder_pan with the hand straight out
        # over the middle of the table (+y of base_link): 270 puts the arm's
        # own plane along +y, and the hand sits about 15 degrees to one side
        # of that plane. Whole turns do not count: 285 and -75 are the same.
        # pan_limit_deg 0 turns the limit off
        self.declare_parameter('pan_front_deg', 285.0)
        self.pan_front = math.radians(self.get_parameter('pan_front_deg').value)
        self.declare_parameter('pan_limit_deg', 50.0)
        self.pan_limit = math.radians(self.get_parameter('pan_limit_deg').value)
        # The second joint (shoulder_lift) is -90 with the upper arm straight
        # up, and nearer 0 as it leans back, away from the table. It goes no
        # further back than this. -90 would be "never past upright", but a
        # closer look at a cup near the robot had it at -79 in a run that
        # worked, and the sweep at -92: -75 lets those through. 0 or more
        # turns the limit off
        self.declare_parameter('lift_back_limit_deg', -75.0)
        self.lift_back = math.radians(self.get_parameter('lift_back_limit_deg').value)
        # The last joint (wrist_3) turns the tool about its own axis and
        # carries almost nothing: on a direct move it may go this many times
        # as fast, and speed up this many times as hard, as the other joints.
        # Was 1. It never takes wrist_3 over joint_speed_limit or
        # joint_accel_limit, though: at 4.8 rad/s the trajectory controller
        # could not keep the joint on the path and aborted the move ("path
        # tolerance violated"). So it only speeds up moves that ask for less
        # than those limits
        self.declare_parameter('wrist_3_pace', 2.0)
        self.wrist_3_pace = float(self.get_parameter('wrist_3_pace').value)
        self.declare_parameter('joint_speed_limit', 2.4)
        self.joint_speed_limit = self.get_parameter('joint_speed_limit').value
        # was 6.0, 9.0 and 36.0: raised for the stirring and then for carrying a cup,
        # the moves that ask for the most
        self.declare_parameter('joint_accel_limit', 54.0)
        self.joint_accel_limit = self.get_parameter('joint_accel_limit').value

        self.active_goal = None  # the GoToPose goal being run, so it can be cancelled

        self.joint_state = None
        self.busy = threading.Lock()  # one motion / gripper command at a time
        self.fail_reason = ''  # why the last move failed, for the GoToPose result

        self.create_subscription(
            JointState, '/joint_states', self._joint_state_callback, 1,
            callback_group=self.cb_group)
        self.exec_ac = ActionClient(
            self, FollowJointTrajectory, TRAJ_ACTION, callback_group=self.cb_group)
        self.gripper_cli = self.create_client(
            Trigger, '/toggle_gripper', callback_group=self.cb_group)
        self.switch_cli = self.create_client(
            SwitchController, '/controller_manager/switch_controller',
            callback_group=self.cb_group)

        # tells us where the wrist really ended up after a move
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.ik_planner = IKPlanner()

        # after free driving, the trajectory controller might not be the active one anymore
        self._switch_to_trajectory_controller()

        self.goto_server = ActionServer(
            self, GoToPose, '/bartender/goto_pose', self._goto_pose_callback,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group)
        self.create_service(
            Trigger, '/bartender/open_gripper', self._open_gripper_callback,
            callback_group=self.cb_group)
        self.create_service(
            Trigger, '/bartender/close_gripper', self._close_gripper_callback,
            callback_group=self.cb_group)

        self.get_logger().info('arm_executor ready')

    # -----------------------------------------------------------
    # Motion
    # -----------------------------------------------------------
    def move_to_pose(self, x, y, z, qx=0.0, qy=1.0, qz=0.0, qw=0.0, direct=False, speed=0.0,
                     accel=0.0, via=()):
        """Plan and execute a move of wrist_3_link to a pose in base_link.

        With `direct`, go in a straight line in joint space if nothing is in
        the way of one, and only otherwise plan as usual. `speed` (rad/s) and
        `accel` (rad/s^2) are the most any joint does in a direct move; 0
        means max_joint_speed and max_joint_accel. A straight line of the
        wrist (a short move that is not direct) runs `speed` over
        max_joint_speed times as fast as it usually does. `via` is a list of
        (x, y, z, qx, qy, qz, qw) poses for a direct move to pass through
        without stopping; with those, the move fails if it cannot be direct.
        On failure, self.fail_reason says why.
        """
        self.fail_reason = ''
        with self.busy:
            if not self._wait_for_joint_state():
                return self._fail('No /joint_states from the arm')
            if direct:
                traj = self._direct_trajectory((x, y, z, qx, qy, qz, qw), via, speed, accel)
                if traj is not None:
                    self.get_logger().info(
                        f'Moving in one go through {len(via)} poses' if via
                        else 'Moving in a straight line in joint space')
                    return self._execute_joint_trajectory(traj)
                if via:
                    return False
            start = self._wrist_position()
            if start is not None and math.dist(start, (x, y, z)) <= self.straight_line_max:
                traj, fraction = self.ik_planner.plan_straight_line(
                    self.joint_state, x, y, z, qx, qy, qz, qw)
                if traj is not None and fraction >= 0.999 \
                        and not self._in_front(traj.joint_trajectory):
                    self.get_logger().warn(
                        'The straight line would take the arm past pan_limit_deg or '
                        'lift_back_limit_deg, planning in joint space')
                elif traj is not None and fraction >= 0.999:
                    self.get_logger().info('Moving in a straight line')
                    # A goal that asks for its own top speed runs that much
                    # faster (or slower) than a straight line usually does. No
                    # joint goes over joint_speed_limit, whatever it asks for
                    asked = speed if speed > 0.0 else self.max_joint_speed
                    return self._execute_joint_trajectory(slow_down(
                        traj.joint_trajectory,
                        self.straight_line_speed * asked / self.max_joint_speed,
                        min(asked, self.joint_speed_limit)))
                else:
                    self.get_logger().info(
                        f'Only {fraction:.0%} of the straight line solved, planning in joint '
                        'space')

            self.fail_reason = ''  # why it could not be direct no longer matters
            target = self._facing_ik(x, y, z, qx, qy, qz, qw)
            if target is None:
                return self._fail(self.fail_reason
                                  or f'No IK answer for ({x:.3f}, {y:.3f}, {z:.3f})')
            return self._plan_and_execute(target)

    def _pan_off(self, pan):
        """Return how far (rad, 0 or more) a base joint angle is from straight ahead."""
        return abs((pan - self.pan_front + math.pi) % (2.0 * math.pi) - math.pi)

    def _front_fault(self, names, positions):
        """Return why these joint angles are not over the front of the robot, or ''.

        The base joint must be within pan_limit_deg of straight ahead, and
        the shoulder no further back than lift_back_limit_deg.
        """
        joints = dict(zip(names, positions))
        pan, lift = joints.get(PAN_JOINT), joints.get(LIFT_JOINT)
        if self.pan_limit > 0.0 and pan is not None \
                and self._pan_off(pan) > self.pan_limit + 1e-6:
            return (f'the base would be turned {math.degrees(self._pan_off(pan)):.0f} degrees '
                    f'from straight ahead, over the {math.degrees(self.pan_limit):.0f} it may '
                    '(pan_limit_deg)')
        if self.lift_back < 0.0 and lift is not None and lift > self.lift_back + 1e-6:
            return (f'the shoulder would lean back to {math.degrees(lift):.0f} degrees, past '
                    f'the {math.degrees(self.lift_back):.0f} it may (lift_back_limit_deg; -90 '
                    'is upright)')
        return ''

    def _in_front(self, joint_traj):
        """True if the arm stays over the front of the robot all along a JointTrajectory.

        A trajectory that starts outside the limits (the arm was tucked away,
        say) is let through: it has to be able to come in.
        """
        names = list(joint_traj.joint_names)
        if not joint_traj.points or self._front_fault(names, joint_traj.points[0].positions):
            return True
        return not any(self._front_fault(names, point.positions) for point in joint_traj.points)

    def _fail(self, reason, warn=False):
        """Log why a move failed, keep it in fail_reason for the goal's result, return None."""
        # Two calls on two lines: rclpy raises "Logger severity cannot be
        # changed between calls" if one line logs at two levels, and that
        # exception ended the goal with an empty result
        if warn:
            self.get_logger().warn(reason)
        else:
            self.get_logger().error(reason)
        self.fail_reason = reason
        return None

    def _direct_trajectory(self, pose, via=(), speed=0.0, accel=0.0):
        """Return the direct move to `pose` through the `via` poses, or None if there is none.

        Each pose is (x, y, z, qx, qy, qz, qw). The move is the straight line
        in joint space to `pose`, or with via poses the smooth curve through
        the joint angles of each of them in turn.
        """
        start = arm_positions(self.joint_state)
        if start is None:
            return self._fail('The arm joints are not all in /joint_states', warn=True)
        knots = [start]
        seed = None
        for waypoint in [*via, pose]:
            # each one starts from the answer for the one before, so they stay together
            seed = self._facing_ik(*waypoint) if seed is None \
                else self.ik_planner.compute_ik(seed, *waypoint)
            angles = arm_positions(seed) if seed is not None else None
            if angles is None:
                x, y, z = waypoint[:3]
                return self._fail(self.fail_reason or (
                    f'No IK answer at ({x:.3f}, {y:.3f}, {z:.3f}) for a direct move'), warn=True)
            knots.append(angles)

        for knot in knots[1:]:
            fault = self._front_fault(ARM_JOINTS, knot)
            if fault:
                return self._fail(f'On this move {fault}: the arm would swing toward the back',
                                  warn=True)

        if via:
            step = max(segment_lengths(knots))
            if step > VIA_MAX_STEP:
                return self._fail(
                    f'A joint would turn {step:.2f} rad between two poses of this move, the arm '
                    'would flip over on the way', warn=True)
        else:
            pan = ARM_JOINTS.index(PAN_JOINT)
            base_turn = abs(knots[1][pan] - start[pan])
            turn = max(abs(b - a) for i, (a, b) in enumerate(zip(start, knots[1])) if i != pan)
            if turn > self.direct_max_turn or base_turn > math.pi:
                return self._fail(
                    f'A direct move would turn the base {base_turn:.2f} rad and another joint '
                    f'{turn:.2f} rad (direct_max_turn = {self.direct_max_turn:.2f})', warn=True)

        states = states_to_check(knots, DIRECT_CHECK_STEP)
        blocked = self.ik_planner.first_blocked(ARM_JOINTS, states)
        if blocked is not None:
            return self._fail(
                f'Something is in the way {blocked / max(len(states) - 1, 1):.0%} along the '
                'direct move', warn=True)
        top_speed = min(speed, self.joint_speed_limit) if speed > 0.0 else self.max_joint_speed
        top_accel = min(accel, self.joint_accel_limit) if accel > 0.0 else self.max_joint_accel
        # wrist_3's share, held to what the controller has been seen to follow
        wrist_3 = max(1.0, min(self.wrist_3_pace, self.joint_speed_limit / top_speed,
                               self.joint_accel_limit / top_accel))
        pace = [wrist_3 if name == 'wrist_3_joint' else 1.0 for name in ARM_JOINTS]
        return joint_line_trajectory(knots, top_speed, top_accel, pace)

    def _facing_ik(self, x, y, z, qx, qy, qz, qw):
        """Return the IK answer for the pose with the base facing it, or None.

        The IK starts from _turned_seed. If its answer has the base joint
        more than ik_max_base_off from that seed's, it is the arm reaching
        back over its shoulder, and going there would swing it round the
        robot: the IK is tried again from seeds with wrist_1 turned
        (IK_RETRY_WRIST_TURNS), one at a time, and the move is refused if
        none of them gives an answer facing the goal.
        """
        seed = self._turned_seed(x, y)
        names = list(seed.name)
        if PAN_JOINT not in names or 'wrist_1_joint' not in names:
            return self.ik_planner.compute_ik(seed, x, y, z, qx, qy, qz, qw)
        pan, wrist_1 = names.index(PAN_JOINT), names.index('wrist_1_joint')
        facing = seed.position[pan]
        off, behind = math.nan, ''
        for turn in (0.0, *IK_RETRY_WRIST_TURNS):
            tried = seed
            if turn:
                tried = JointState()
                tried.header = seed.header
                tried.name = names
                tried.position = [p + turn if i == wrist_1 else p
                                  for i, p in enumerate(seed.position)]
            answer = self.ik_planner.compute_ik(tried, x, y, z, qx, qy, qz, qw)
            if answer is None or PAN_JOINT not in answer.name:
                continue
            fault = self._front_fault(answer.name, answer.position)
            if fault:
                behind = fault
                continue
            off = abs(answer.position[list(answer.name).index(PAN_JOINT)] - facing)
            if off <= self.ik_max_base_off:
                return answer
        if behind and math.isnan(off):
            return self._fail(
                f'With the only IK answers for ({x:.3f}, {y:.3f}, {z:.3f}) {behind}. Not '
                'moving there')
        if not math.isnan(off):
            return self._fail(
                f'The only IK answers for ({x:.3f}, {y:.3f}, {z:.3f}) have the base turned '
                f'{off:.2f} rad from facing it (ik_max_base_off = {self.ik_max_base_off:.2f}): '
                'the arm would reach back over its shoulder and swing round the robot. '
                'Not moving there')
        return None

    def _turned_seed(self, x, y):
        """Return the joint state to start the IK for a move to (x, y, ...) from.

        It is where the arm is now, with the base joint turned so the wrist
        points at (x, y). The IK then lands on the answer nearest that, which
        is the one that turns the base and little else. For a pose that is
        the current one turned about the base, it is the answer itself.
        """
        wrist = self._wrist_position()
        if (wrist is None or PAN_JOINT not in self.joint_state.name
                or math.hypot(wrist[0], wrist[1]) < 0.05 or math.hypot(x, y) < 0.05):
            return self.joint_state
        turn = math.atan2(y, x) - math.atan2(wrist[1], wrist[0])
        turn = (turn + math.pi) % (2.0 * math.pi) - math.pi
        seed = JointState()
        seed.header = self.joint_state.header
        seed.name = list(self.joint_state.name)
        seed.position = [p + turn if name == PAN_JOINT else p
                         for name, p in zip(seed.name, self.joint_state.position)]
        return seed

    def _plan_and_execute(self, target_joint_state):
        # The planned path keeps the arm over the front too, if it is there
        # now (an arm tucked away behind has to be able to come in)
        keep = []
        state = self.joint_state
        if state is not None and not self._front_fault(state.name, state.position):
            now = dict(zip(state.name, state.position))
            if self.pan_limit > 0.0 and PAN_JOINT in now:
                pan = now[PAN_JOINT]
                # the same angle as pan_front, in the turn the joint is in now
                middle = pan - ((pan - self.pan_front + math.pi) % (2.0 * math.pi) - math.pi)
                keep.append((PAN_JOINT, middle, self.pan_limit))
            if self.lift_back < 0.0 and LIFT_JOINT in now:
                # from the limit forward to lying flat over the table and a bit more
                keep.append((LIFT_JOINT, self.lift_back - LIFT_RANGE / 2.0, LIFT_RANGE / 2.0))
        for _ in range(PLAN_TRIES):
            traj = self.ik_planner.plan_to_joints(target_joint_state, keep)
            if traj is None:
                return self._fail('MoveIt could not plan a path there'
                                  + (' with the arm kept over the front (pan_limit_deg, '
                                     'lift_back_limit_deg)' if keep else ''))
            if self._in_front(traj.joint_trajectory):
                return self._execute_joint_trajectory(traj.joint_trajectory)
            self.get_logger().warn('That plan swings the arm toward the back, planning again')
        return self._fail('MoveIt only found paths that swing the arm toward the back, past '
                          'pan_limit_deg or lift_back_limit_deg. Not moving')

    def _execute_joint_trajectory(self, joint_traj):
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            return self._fail(f'{TRAJ_ACTION} not available')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        goal_handle = self._wait(self.exec_ac.send_goal_async(goal), timeout_sec=5.0)
        if goal_handle is None or not goal_handle.accepted:
            return self._fail('The trajectory controller rejected the trajectory')

        self.get_logger().info('Executing...')
        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            if self.active_goal is not None and self.active_goal.is_cancel_requested:
                self.get_logger().warn('Cancelled, stopping the arm')
                self._wait(goal_handle.cancel_goal_async(), timeout_sec=5.0)
                return self._fail('Cancelled', warn=True)
            time.sleep(0.01)
        wrapped = result_future.result() if result_future.done() else None
        if wrapped is None:
            return self._fail('No result from the trajectory controller')

        result = wrapped.result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return self._fail(
                f'Execution failed, code {result.error_code}: {result.error_string}')

        self.get_logger().info('Execution complete.')
        return True

    # -----------------------------------------------------------
    # Gripper
    # -----------------------------------------------------------
    def open_gripper(self):
        return self._set_gripper(True)

    def close_gripper(self):
        return self._set_gripper(False)

    def _set_gripper(self, want_open):
        with self.busy:
            name = 'open' if want_open else 'closed'
            if self.gripper_open == want_open:
                self.get_logger().info(f'Gripper already {name}')
                return True

            if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().error('Gripper service not available')
                return False

            response = self._wait(self.gripper_cli.call_async(Trigger.Request()), timeout_sec=5.0)
            if response is None or not response.success:
                self.get_logger().error('Gripper toggle failed, its state is now unknown')
                return False

            self.gripper_open = want_open
            time.sleep(GRIPPER_SETTLE_SEC)
            self.get_logger().info(f'Gripper {name}')
            return True

    # -----------------------------------------------------------
    # ROS interface
    # -----------------------------------------------------------
    def _joint_state_callback(self, msg: JointState):
        self.joint_state = msg

    def _goto_pose_callback(self, goal_handle):
        result = GoToPose.Result()
        self.active_goal = goal_handle
        try:
            result.success, result.distance, result.message = self._goto_pose(
                goal_handle.request)
        finally:
            self.active_goal = None
        if goal_handle.is_cancel_requested:
            result.success, result.message = False, 'Cancelled'
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            self.get_logger().error(result.message)
            goal_handle.abort()
        return result

    def _goto_pose(self, request):
        """Run a GoToPose goal. Returns (arrived, meters from the pose, message)."""
        target = request.pose
        if target.header.frame_id not in ('', BASE_FRAME):
            return False, math.nan, f'Goal is in {target.header.frame_id}, expected {BASE_FRAME}'
        if request.via and not request.direct:
            return False, math.nan, 'Only a direct move can have via poses'

        def flat(pose):
            p, q = pose.position, pose.orientation
            return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        p = target.pose.position
        if not self.move_to_pose(
                *flat(target.pose), direct=request.direct, speed=request.max_joint_speed,
                accel=request.max_joint_accel, via=[flat(pose) for pose in request.via]):
            return False, math.nan, self.fail_reason or 'Could not solve or run the move'

        distance = self._settle((p.x, p.y, p.z))
        if math.isnan(distance):
            return False, distance, f'No {BASE_FRAME} -> {WRIST_FRAME} in TF to check arrival'
        if distance > self.arrive_tolerance:
            return False, distance, f'Stopped {distance * 100:.1f} cm from the goal'
        return True, distance, 'Arrived'

    def _open_gripper_callback(self, request, response):
        response.success = self.open_gripper()
        return response

    def _close_gripper_callback(self, request, response):
        response.success = self.close_gripper()
        return response

    # -----------------------------------------------------------
    # Helpers
    # -----------------------------------------------------------
    def _wait(self, future, timeout_sec=None):
        """Block until a future is done. Another executor thread has to be spinning us."""
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if timeout_sec is not None and time.monotonic() - start > timeout_sec:
                return None
            time.sleep(0.01)
        return future.result() if future.done() else None

    def _wrist_position(self):
        """Return (x, y, z) of wrist_3_link in base_link now, or None if TF does not have it."""
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, WRIST_FRAME, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)

    def _settle(self, target):
        """Wait for wrist_3_link to be within arrive_tolerance of target (x, y, z).

        Returns the last distance measured in meters, or NaN if TF never had the wrist.
        """
        distance = math.nan
        start = time.monotonic()
        while rclpy.ok() and time.monotonic() - start < ARM_SETTLE_SEC:
            try:
                tf = self.tf_buffer.lookup_transform(BASE_FRAME, WRIST_FRAME, Time())
            except TransformException:
                pass
            else:
                t = tf.transform.translation
                distance = math.dist((t.x, t.y, t.z), target)
                if distance <= self.arrive_tolerance:
                    break
            time.sleep(0.05)
        return distance

    def _wait_for_joint_state(self, timeout_sec=5.0):
        start = time.monotonic()
        while rclpy.ok() and self.joint_state is None:
            if time.monotonic() - start > timeout_sec:
                self.get_logger().error('No /joint_states yet, is the robot driver running?')
                return False
            time.sleep(0.05)
        return self.joint_state is not None

    def _switch_to_trajectory_controller(self):
        # only called from __init__, before the executor is spinning us
        if not self.switch_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                'No controller_manager, assuming the trajectory controller is already active')
            return
        req = SwitchController.Request()
        req.activate_controllers = ['scaled_joint_trajectory_controller']
        req.deactivate_controllers = ['freedrive_mode_controller', 'forward_position_controller',
                                      'forward_velocity_controller']
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        future = self.switch_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None or not future.result().ok:
            self.get_logger().warn('Could not switch to scaled_joint_trajectory_controller')


def main(args=None):
    rclpy.init(args=args)
    node = ArmExecutor()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ik_planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
