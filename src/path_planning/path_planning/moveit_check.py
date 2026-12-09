"""Ask MoveIt whether a move can be solved, without moving the arm.

Also puts boxes (the table) into MoveIt's planning scene, which the execution
node's plans then avoid too, since both talk to the same move_group.

The planner uses this to decide how to hold a cup before it touches it.
IK is the lab 5 call (/compute_ik) and the straight line is the lab 3 call
(/compute_cartesian_path). Like lab 5's IKPlanner, this is its own node so
its calls can block while the planner's callbacks wait.
"""
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPlanningScene,
                             GetPositionIK)
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

GROUP_NAME = 'ur_manipulator'
LINK_NAME = 'wrist_3_link'
BASE_FRAME = 'base_link'

CALL_TIMEOUT_SEC = 10.0
LINE_MAX_STEP = 0.01  # MoveIt checks the straight line every this many meters
# MoveIt cuts the line short where the joints would have to jump (an elbow or
# wrist flip). Bigger is more lenient, and 0 turns the check off as lab 3 did.
LINE_JUMP_THRESHOLD = 5.0


# The links the arm could fold onto the camera with. Every other link of the
# robot is on the tool, next to the camera, and may touch the sphere round it.
ARM_BODY_LINKS = ('world', 'base', 'base_link', 'base_link_inertia', 'shoulder_link',
                  'upper_arm_link', 'forearm_link', 'wrist_1_link', 'wrist_2_link', 'table')


def _pose(x, y, z, quat):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    orientation = pose.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = quat
    return pose


class MoveItCheck(Node):
    def __init__(self):
        super().__init__('moveit_check')

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.line_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.get_scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')

        for srv, name in [(self.ik_client, 'compute_ik'),
                          (self.line_client, 'compute_cartesian_path')]:
            while not srv.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Waiting for /{name} service...')

    def compute_ik(self, seed_joint_state, x, y, z, quat):
        """Return the JointState that puts wrist_3_link at the pose, or None."""
        req = GetPositionIK.Request()
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(sec=2)
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.robot_state.joint_state = seed_joint_state
        req.ik_request.ik_link_name = LINK_NAME
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose = _pose(x, y, z, quat)

        result = self._call(self.ik_client, req)
        if result is None or result.error_code.val != result.error_code.SUCCESS:
            return None
        return result.solution.joint_state

    def straight_line_fraction(self, start_joint_state, points, quat):
        """Return how much of a straight-line path MoveIt could solve, 0 to 1.

        The path starts from start_joint_state and visits each (x, y, z) in
        points in turn, holding the orientation `quat` the whole way.
        """
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.header.stamp = self.get_clock().now().to_msg()
        req.start_state.joint_state = start_joint_state
        req.start_state.is_diff = True
        req.group_name = GROUP_NAME
        req.link_name = LINK_NAME
        req.waypoints = [_pose(x, y, z, quat) for x, y, z in points]
        req.max_step = LINE_MAX_STEP
        req.jump_threshold = LINE_JUMP_THRESHOLD
        req.avoid_collisions = True

        result = self._call(self.line_client, req)
        return 0.0 if result is None else float(result.fraction)

    def add_box(self, name, center, size):
        """Add (or move) a box in the planning scene. True if MoveIt took it.

        center is (x, y, z) of the middle of the box in base_link and size its
        (x, y, z) lengths, in meters.
        """
        if not self.scene_client.wait_for_service(timeout_sec=5.0):
            return False
        box = CollisionObject()
        box.header.frame_id = BASE_FRAME
        box.id = name
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                         dimensions=[float(v) for v in size])]
        box.primitive_poses = [_pose(*center, (0.0, 0.0, 0.0, 1.0))]
        box.operation = CollisionObject.ADD

        request = ApplyPlanningScene.Request()
        request.scene = PlanningScene(is_diff=True)
        request.scene.world.collision_objects = [box]
        result = self._call(self.scene_client, request)
        return result is not None and result.success

    def attach_sphere(self, name, link, center, radius):
        """Fix a sphere to a link of the robot, for collision checking. True if MoveIt took it.

        center is (x, y, z) of its middle in the frame of `link`, in meters.
        From then on IK, plans and state validity checks refuse any pose in
        which the sphere touches the table or the arm. It may touch `link`
        and whatever else is on the tool: every link of the robot that is
        not one of ARM_BODY_LINKS.
        """
        if not self.scene_client.wait_for_service(timeout_sec=5.0):
            return False
        sphere = AttachedCollisionObject()
        sphere.link_name = link
        sphere.object.header.frame_id = link
        sphere.object.id = name
        sphere.object.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE,
                                                   dimensions=[float(radius)])]
        sphere.object.primitive_poses = [_pose(*center, (0.0, 0.0, 0.0, 1.0))]
        sphere.object.operation = CollisionObject.ADD
        sphere.touch_links = self._tool_links(link)

        request = ApplyPlanningScene.Request()
        request.scene = PlanningScene(is_diff=True)
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [sphere]
        result = self._call(self.scene_client, request)
        return result is not None and result.success

    def _tool_links(self, link):
        """Return `link` and the robot's links beyond the arm itself: the flange, the gripper."""
        names = []
        if self.get_scene_client.wait_for_service(timeout_sec=2.0):
            request = GetPlanningScene.Request()
            request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            result = self._call(self.get_scene_client, request)
            if result is not None:
                names = list(result.scene.allowed_collision_matrix.entry_names)
        if not names:
            self.get_logger().warn(
                'Could not ask MoveIt for the robot\'s links: if the gripper is in its model, '
                'the sphere on the camera may count as touching it')
            names = ['flange', 'tool0']
        return sorted({link, *(n for n in names if n not in ARM_BODY_LINKS)})

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_SEC)
        return future.result() if future.done() else None
