"""Put the table and the camera's guard sphere into MoveIt's planning scene.

The execution node's IK, plans and collision checks then avoid them too,
since both talk to the same move_group. The planner asks MoveIt nothing
else: whether a move can be done is for the execution node to find out, by
trying it (see GoToPose's `exact`). Like lab 5's IKPlanner, this is its own
node so its calls can block while the planner's callbacks wait.
"""
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

BASE_FRAME = 'base_link'

CALL_TIMEOUT_SEC = 10.0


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

        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.get_scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')

        # the planner waits here until MoveIt is up
        while not self.scene_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for the /apply_planning_scene service...')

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
        From then on the execution node's IK, plans and state validity
        checks refuse any pose in which the sphere touches the table or the
        arm. It may touch `link` and whatever else is on the tool: every link
        of the robot that is not one of ARM_BODY_LINKS.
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
