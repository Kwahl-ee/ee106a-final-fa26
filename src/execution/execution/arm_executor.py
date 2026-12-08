import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from execution.ik import IKPlanner

BASE_FRAME = 'base_link'
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
GRIPPER_SETTLE_SEC = 1.0  # the toggle service returns before the fingers finish moving


class ArmExecutor(Node):
    """Moves the UR7e to poses and opens/closes the gripper.

    Poses are for wrist_3_link in base_link, same as the IK planner. The blocking
    methods (move_to_pose, move_to_joints, open_gripper, close_gripper) must not
    be called from the thread that spins this node; main() spins it with a
    MultiThreadedExecutor so the callbacks below can call them.
    """

    def __init__(self):
        super().__init__('arm_executor')
        self.cb_group = ReentrantCallbackGroup()

        # /toggle_gripper only toggles, so we have to track the state ourselves
        self.declare_parameter('gripper_open_at_start', True)
        self.gripper_open = self.get_parameter('gripper_open_at_start').value

        self.joint_state = None
        self.busy = threading.Lock()  # one motion / gripper command at a time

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

        self.ik_planner = IKPlanner()

        # after free driving, the trajectory controller might not be the active one anymore
        self._switch_to_trajectory_controller()

        self.create_subscription(
            PoseStamped, '/bartender/goto_pose', self._goto_pose_callback, 1,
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
    def move_to_pose(self, x, y, z, qx=0.0, qy=1.0, qz=0.0, qw=0.0):
        """Plan and execute a move of wrist_3_link to a pose in base_link."""
        with self.busy:
            if not self._wait_for_joint_state():
                return False
            target = self.ik_planner.compute_ik(self.joint_state, x, y, z, qx, qy, qz, qw)
            if target is None:
                self.get_logger().error(f'No IK solution for ({x:.3f}, {y:.3f}, {z:.3f})')
                return False
            return self._plan_and_execute(target)

    def move_to_joints(self, target_joint_state):
        """Plan and execute a move to a JointState."""
        with self.busy:
            return self._plan_and_execute(target_joint_state)

    def _plan_and_execute(self, target_joint_state):
        traj = self.ik_planner.plan_to_joints(target_joint_state)
        if traj is None:
            self.get_logger().error('Failed to plan to target')
            return False
        return self._execute_joint_trajectory(traj.joint_trajectory)

    def _execute_joint_trajectory(self, joint_traj):
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f'{TRAJ_ACTION} not available')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        goal_handle = self._wait(self.exec_ac.send_goal_async(goal), timeout_sec=5.0)
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            return False

        self.get_logger().info('Executing...')
        wrapped = self._wait(goal_handle.get_result_async())
        if wrapped is None:
            self.get_logger().error('No result from the trajectory controller')
            return False

        result = wrapped.result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f'Execution failed, code {result.error_code}: {result.error_string}')
            return False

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

    def _goto_pose_callback(self, msg: PoseStamped):
        if msg.header.frame_id not in ('', BASE_FRAME):
            self.get_logger().error(
                f'Goal is in {msg.header.frame_id}, expected {BASE_FRAME}. Ignoring.')
            return
        p, q = msg.pose.position, msg.pose.orientation
        self.move_to_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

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
    except KeyboardInterrupt:
        pass
    finally:
        node.ik_planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
