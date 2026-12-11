import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetCartesianPath, GetPositionIK, GetMotionPlan, GetStateValidity
from moveit_msgs.msg import PositionIKRequest, Constraints, JointConstraint
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
import sys

CALL_TIMEOUT_SEC = 15.0  # give up on a MoveIt call that has not answered by then
VALID_TIMEOUT_SEC = 2.0  # a state validity check answers in milliseconds


# Example usage:
# -------------------------------------------------
# current joint state (replace with your robot's)
# current_state = JointState()
# current_state.name = [
#     'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
#     'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
# ]
# current_state.position = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]

# Compute IK for target point
# ik_solution = node.compute_ik(current_state, 0.4, 0.1, 0.3)

# if ik_solution:
#     # Plan motion to the found joint configuration
#     trajectory = node.plan_to_joints(ik_solution)
#     if trajectory:
#         node.get_logger().info('Trajectory ready to execute.')


class IKPlanner(Node):
    def __init__(self):
        super().__init__('ik_planner')

        # ---- Clients ----
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.line_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')

        self.valid_client = self.create_client(GetStateValidity, '/check_state_validity')

        for srv, name in [(self.ik_client, 'compute_ik'),
                          (self.plan_client, 'plan_kinematic_path'),
                          (self.line_client, 'compute_cartesian_path'),
                          (self.valid_client, 'check_state_validity')]:
            while not srv.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Waiting for /{name} service...')

    # -----------------------------------------------------------
    # TODO: Compute IK for a given (x, y, z) + quat and current robot joint state
    # -----------------------------------------------------------
    def compute_ik(self, current_joint_state, x, y, z,
                   qx=0.0, qy=1.0, qz=0.0, qw=0.0): # Think about why the default quaternion is like this. Why is qy=1?
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pos = pose.pose.position
        quat = pose.pose.orientation # TODO: There are multiple parts/lines to fill here!
        pos.x, pos.y, pos.z = x, y, z
        quat.x, quat.y, quat.z, quat.w = qx, qy, qz, qw


        ik_req = GetPositionIK.Request()
        # TODO: Lookup the format for ik request and build ik_req by filling in necessary parameters. What is your end-effector link name?
        ik_req.ik_request.avoid_collisions = True
        ik_req.ik_request.timeout = Duration(sec=5)
        ik_req.ik_request.group_name = 'ur_manipulator'
        ik_req.ik_request.robot_state.joint_state = current_joint_state
        ik_req.ik_request.pose_stamped = pose
        ik_req.ik_request.ik_link_name = "wrist_3_link"

        future = self.ik_client.call_async(ik_req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_SEC)

        if not future.done() or future.result() is None:
            self.get_logger().error('IK service failed.')
            return None

        result = future.result()
        if result.error_code.val != result.error_code.SUCCESS:
            self.get_logger().error(f'IK failed, code: {result.error_code.val}')
            return None

        self.get_logger().info('IK solution found.')
        return result.solution.joint_state

    # -----------------------------------------------------------
    # Plan motion given a desired joint configuration
    # -----------------------------------------------------------
    def plan_to_joints(self, target_joint_state, keep=None):
        """Plan to the joint angles of target_joint_state. Returns the trajectory, or None.

        `keep` is a list of (joint name, middle, tolerance) in radians: each
        of those joints must stay within the tolerance of its middle all the
        way, not only at the goal. The arm must be inside those ranges
        already.
        """
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = 'ur_manipulator'
        req.motion_plan_request.allowed_planning_time = 5.0
        req.motion_plan_request.planner_id = "RRTConnectkConfigDefault"
        # start from where the arm is now. Without this MoveIt does the same,
        # but logs "Found empty JointState message" four times per plan.
        req.motion_plan_request.start_state.is_diff = True

        goal_constraints = Constraints()
        for name, pos in zip(target_joint_state.name, target_joint_state.position):
            goal_constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=pos,
                    # 0.01 rad per joint could leave the wrist over a centimeter off
                    tolerance_above=0.001,
                    tolerance_below=0.001,
                    weight=1.0
                )
            )

        req.motion_plan_request.goal_constraints.append(goal_constraints)
        for name, middle, tolerance in keep or ():
            req.motion_plan_request.path_constraints.joint_constraints.append(
                JointConstraint(joint_name=name, position=float(middle),
                                tolerance_above=float(tolerance),
                                tolerance_below=float(tolerance), weight=1.0))
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_SEC)

        if not future.done() or future.result() is None:
            self.get_logger().error('Planning service failed.')
            return None

        result = future.result()
        if result.motion_plan_response.error_code.val != 1:
            self.get_logger().error('Planning failed.')
            return None

        self.get_logger().info('Motion plan computed successfully.')
        return result.motion_plan_response.trajectory

    # -----------------------------------------------------------
    # Plan a straight line of wrist_3_link (lab 3's compute_cartesian_path)
    # -----------------------------------------------------------
    def plan_straight_line(self, current_joint_state, x, y, z,
                           qx=0.0, qy=1.0, qz=0.0, qw=0.0, max_step=0.005):
        """Return (RobotTrajectory, fraction) for a straight line to the pose.

        The orientation is turned evenly along the way, so a tool that starts
        and ends pointing down points down the whole way. fraction is how much
        of the line MoveIt could solve, 0 to 1; the trajectory is None if the
        call failed.
        """
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.header.stamp = self.get_clock().now().to_msg()
        req.start_state.joint_state = current_joint_state
        req.start_state.is_diff = True
        req.group_name = 'ur_manipulator'
        req.link_name = 'wrist_3_link'
        goal = Pose()
        goal.position.x, goal.position.y, goal.position.z = float(x), float(y), float(z)
        goal.orientation.x, goal.orientation.y = float(qx), float(qy)
        goal.orientation.z, goal.orientation.w = float(qz), float(qw)
        req.waypoints = [goal]
        req.max_step = max_step
        req.jump_threshold = 5.0  # cut the line where the joints would jump (a flip)
        req.avoid_collisions = True

        future = self.line_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_SEC)
        if not future.done() or future.result() is None:
            self.get_logger().error('Cartesian path service failed.')
            return None, 0.0
        result = future.result()
        return result.solution, float(result.fraction)


    # -----------------------------------------------------------
    # Ask MoveIt whether joint states are free of collisions
    # -----------------------------------------------------------
    def first_blocked(self, joint_names, states):
        """Return the index of the first state MoveIt will not allow, or None if all are fine.

        `states` is a list of joint angle lists, in the order of joint_names.
        A state is not allowed if the arm would touch itself or anything in
        the planning scene there, or a joint would be past its limit. Joints
        not named stay where they are now. If MoveIt does not answer, the
        state it did not answer for counts as blocked.

        One request at a time: a service keeps only its last 10 requests, so
        sending them all at once loses the first ones, and they are never
        answered.
        """
        for i, positions in enumerate(states):
            req = GetStateValidity.Request()
            req.group_name = 'ur_manipulator'
            req.robot_state.joint_state.name = list(joint_names)
            req.robot_state.joint_state.position = [float(p) for p in positions]
            req.robot_state.is_diff = True
            future = self.valid_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=VALID_TIMEOUT_SEC)
            if not future.done() or future.result() is None:
                self.get_logger().error('State validity service did not answer.')
                return i
            if not future.result().valid:
                return i
        return None


def main(args=None):
    rclpy.init(args=args)
    node = IKPlanner()

    # ---------- Test setup ----------
    current_state = JointState()
    current_state.name = [
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
    ]

    current_state.position = [4.722, -1.850, -1.425, -1.405, 1.593, -3.141]

    # ---------- Run IK ----------
    node.get_logger().info("Testing IK computation...")
    ik_result = node.compute_ik(current_state, 0.125, 0.611, 0.423)

    # ---------- Check correctness ----------
    if ik_result is None:
        node.get_logger().error("IK computation returned None.")
        sys.exit(1)

    if not hasattr(ik_result, "name") or not hasattr(ik_result, "position"):
        node.get_logger().error("IK result missing required fields (name, position).")
        sys.exit(1)

    if len(ik_result.name) != len(ik_result.position):
        node.get_logger().error("IK joint names and positions length mismatch.")
        sys.exit(1)

    if len(ik_result.name) < 6:
        node.get_logger().error("IK returned fewer than 6 joints — likely incorrect.")
        sys.exit(1)

    node.get_logger().info("IK check passed.")
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()