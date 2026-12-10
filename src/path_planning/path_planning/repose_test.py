"""repose_test: measure the beads' angle of repose by tipping a cup step by step.

    ros2 launch path_planning repose.launch.py          # terminal 2: MoveIt and the executor
    ros2 run path_planning repose_test                  # terminal 3: this, it reads the keyboard

The arm goes to a hold pose over the table and opens the gripper. Hand it a
cup with beads standing level in it, its lip between the fingers (one
inside, one outside, as the planner grips), and press Enter: it closes.
Type how deep the beads stand, from the inside floor, in cm. Then each
Enter tips the cup `step_deg` further about its pouring lip, the lip
opposite the fingers. Hold a bowl under that lip. When the first beads come
out, type p: the cup's tilt is recorded and turned into the angle of repose
the planner's pour model needs to expect the first beads at that tilt
(repose_from_first_out). The cup's tilt is the gripper's plus
CUP_GRIP_TILT_DEG, how far the cup hangs off the fingers toward the pouring
lip; both are shown. The cup then goes back upright for another try.

Keys, each followed by Enter:
    (nothing)  tip step_deg further
    b          tip back one step
    p          the first beads came out at this tilt: record it
    s N        tip N degrees per step from now on
    u          back upright
    q          back upright, hand the cup back, and stop

Each try is added to ~/bartender_runs/repose.csv (the `csv` parameter). At
the end the mean is printed: put it in BEAD_REPOSE_DEG in planner_node.py
for that color of beads. Parameters: hold_x, hold_y (where the gripped lip is, m in
base_link, default (0, 0.40)), lip_height (how high the lip is held above the table),
toward_deg (the direction the cup pours toward, in base_link; NaN = straight
away from the robot), step_deg, speed (top joint speed, rad/s).
"""
import csv
import math
import os
import time

import rclpy
from bartender_interfaces.action import GoToPose
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger

from path_planning.planner_node import (BASE_FRAME, CLOSE_GRIPPER_SERVICE, CUP_INNER_DEPTH,
                                        CUP_GRIP_TILT_DEG, CUP_LIP_DIAMETER, GOTO_POSE_ACTION,
                                        GRASP_DEPTH, GRIPPER_LENGTH, OPEN_GRIPPER_SERVICE,
                                        POUR_VIA_DEG, TABLE_Z, finger_yaw, grip_hang,
                                        hanging_lip, repose_from_first_out, tilt_steps,
                                        tilted_pose)

MOVE_TIMEOUT_SEC = 60.0


class ReposeTest(Node):
    def __init__(self):
        super().__init__('repose_test')
        # close in: tipped over, the wrist swings out about 25 cm past the lip
        self.hold_x = float(self.declare_parameter('hold_x', 0.0).value)
        self.hold_y = float(self.declare_parameter('hold_y', 0.40).value)
        # high enough that the tipped wrist stays well clear of the table
        self.lip_height = float(self.declare_parameter('lip_height', 0.30).value)
        self.toward_deg = float(self.declare_parameter('toward_deg', math.nan).value)
        self.step = math.radians(float(self.declare_parameter('step_deg', 2.0).value))
        self.speed = float(self.declare_parameter('speed', 0.3).value)
        self.csv = os.path.expanduser(
            self.declare_parameter('csv', '~/bartender_runs/repose.csv').value)

        self.goto_cli = ActionClient(self, GoToPose, GOTO_POSE_ACTION)
        self.open_cli = self.create_client(Trigger, OPEN_GRIPPER_SERVICE)
        self.close_cli = self.create_client(Trigger, CLOSE_GRIPPER_SERVICE)

        if math.isnan(self.toward_deg):
            self.toward = math.atan2(self.hold_y, self.hold_x)  # away from the robot
        else:
            self.toward = math.radians(self.toward_deg)
        self.yaw = finger_yaw(self.toward)  # fingers close across the lip, as in a pour
        lip_z = TABLE_Z + self.lip_height
        # wrist_3_link above the gripped lip; the cup pours over the lip
        # across from it, CUP_LIP_DIAMETER further along `toward`
        self.wrist = (self.hold_x, self.hold_y, lip_z - GRASP_DEPTH + GRIPPER_LENGTH)
        # held across from the pouring lip, the cup hangs tipped toward it
        self.hang = grip_hang(True)
        self.pivot = hanging_lip((self.hold_x + CUP_LIP_DIAMETER * math.cos(self.toward),
                                  self.hold_y + CUP_LIP_DIAMETER * math.sin(self.toward), lip_z),
                                 self.toward, self.hang, True)
        self.tilt = 0.0  # of the gripper; the cup is self.hang more
        self.results = []

    # ---- talking to the executor ------------------------------------------
    def _wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def grip(self, open_it):
        client = self.open_cli if open_it else self.close_cli
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('The gripper services are not up: is the executor running '
                               '(ros2 launch path_planning repose.launch.py)?')
        answer = self._wait(client.call_async(Trigger.Request()), 10.0)
        if answer is None or not answer.success:
            raise RuntimeError('The gripper did not ' + ('open' if open_it else 'close'))

    def tip_to(self, tilt):
        """Tip the cup to `tilt` (radians from upright) about its pouring lip.

        One direct move through poses POUR_VIA_DEG apart, so the cup turns
        about the lip and does not swing. Returns False if the executor
        could not do it; the arm has then not moved.
        """
        goal = GoToPose.Goal()
        goal.pose.header.frame_id = BASE_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.direct = True
        goal.max_joint_speed = self.speed
        for angle in tilt_steps(self.tilt, tilt, POUR_VIA_DEG)[:-1]:
            goal.via.append(self._pose(angle))
        goal.pose.pose = self._pose(tilt)
        if not self.goto_cli.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/bartender/goto_pose is not up: is the executor running?')
        handle = self._wait(self.goto_cli.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error('The executor turned the move down')
            return False
        result = self._wait(handle.get_result_async(), MOVE_TIMEOUT_SEC)
        if result is None or not result.result.success:
            why = result.result.message if result else 'it took too long'
            self.get_logger().error(f'Could not tip to {math.degrees(tilt):.0f} degrees: {why}')
            return False
        self.tilt = tilt
        return True

    def _pose(self, tilt):
        position, quat = tilted_pose(self.wrist, self.yaw, self.pivot, self.toward, tilt)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
        return pose

    # ---- the test -----------------------------------------------------------
    def run(self):
        print(f'Going to the hold pose: the gripped lip at ({self.hold_x:.2f}, '
              f'{self.hold_y:.2f}), {self.lip_height * 100:.0f} cm over the table, pouring '
              f'toward {math.degrees(self.toward):.0f} degrees.')
        if not self.tip_to(0.0):
            return
        self.grip(open_it=True)
        input('Put the cup\'s lip between the fingers (one inside, one outside), '
              'then press Enter to close the gripper. ')
        self.grip(open_it=False)
        try:
            while self.one_try():
                pass
        finally:
            self.finish()

    def one_try(self):
        """Tip until the beads pour and record it. Return False to stop."""
        while True:
            text = input('How deep do the beads stand, from the inside floor, in cm '
                         '(level them first; q to stop)? ').strip()
            if text.lower() == 'q':
                return False
            try:
                bead_height = float(text) / 100.0
            except ValueError:
                continue
            if 0.0 < bead_height <= CUP_INNER_DEPTH:
                break
            print(f'That is not inside the cup (CUP_INNER_DEPTH is '
                  f'{CUP_INNER_DEPTH * 100:.0f} cm).')
        print('Hold a bowl under the far lip. Enter: tip more, b: back, p: beads came out, '
              's N: N degrees a step, u: upright, q: stop.')
        while True:
            key = input(f'[gripper {math.degrees(self.tilt):.0f}, cup '
                        f'{math.degrees(self.tilt + self.hang):.0f} degrees] ').strip().lower()
            if key == '':
                self.tip_to(self.tilt + self.step)
            elif key == 'b':
                self.tip_to(max(0.0, self.tilt - self.step))
            elif key.startswith('s'):
                try:
                    self.step = math.radians(float(key[1:]))
                except ValueError:
                    print('Type s and a number of degrees, like s 1')
            elif key == 'u':
                self.tip_to(0.0)
            elif key == 'q':
                return False
            elif key == 'p':
                self.record(bead_height)
                print('Going back upright. Pour the beads back, level them, and measure again.')
                self.tip_to(0.0)
                return True

    def record(self, bead_height):
        first_out = self.tilt + self.hang  # the cup's own tilt
        repose = repose_from_first_out(first_out, bead_height)
        # the beads may have been ready to go a step earlier
        earlier = repose_from_first_out(max(0.0, first_out - self.step), bead_height)
        print(f'First beads out with the cup at {math.degrees(first_out):.1f} degrees (the '
              f'gripper at {math.degrees(self.tilt):.1f}, plus CUP_GRIP_TILT_DEG '
              f'{CUP_GRIP_TILT_DEG:.0f}) with the beads {bead_height * 100:.1f} cm deep: '
              f'angle of repose {repose:.1f} degrees (at least {earlier:.1f}, from one step '
              'earlier).')
        if math.isnan(repose):
            print('No angle of repose fits that: check the bead depth and CUP_INNER_* in '
                  'planner_node.py.')
        else:
            self.results.append(repose)
        os.makedirs(os.path.dirname(self.csv), exist_ok=True)
        new = not os.path.exists(self.csv)
        with open(self.csv, 'a', newline='') as out:
            writer = csv.writer(out)
            if new:
                writer.writerow(['time', 'bead_height_cm', 'gripper_deg', 'cup_grip_tilt_deg',
                                 'first_out_deg', 'step_deg', 'repose_deg',
                                 'repose_one_step_earlier_deg'])
            writer.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), f'{bead_height * 100:.1f}',
                             f'{math.degrees(self.tilt):.1f}', f'{CUP_GRIP_TILT_DEG:.1f}',
                             f'{math.degrees(first_out):.1f}', f'{math.degrees(self.step):.1f}',
                             f'{repose:.1f}', f'{earlier:.1f}'])
        print(f'Added to {self.csv}.')

    def finish(self):
        if self.tilt != 0.0:
            self.tip_to(0.0)
        input('Hold the cup, then press Enter to open the gripper. ')
        self.grip(open_it=True)
        if self.results:
            mean = sum(self.results) / len(self.results)
            print(f'{len(self.results)} tries, angle of repose {mean:.1f} degrees on average '
                  f'({", ".join(f"{r:.1f}" for r in self.results)}). Put it in '
                  'BEAD_REPOSE_DEG in planner_node.py for these beads.')


def main(args=None):
    rclpy.init(args=args)
    node = ReposeTest()
    try:
        node.run()
    except (KeyboardInterrupt, EOFError):
        pass
    except RuntimeError as error:
        node.get_logger().error(str(error))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
