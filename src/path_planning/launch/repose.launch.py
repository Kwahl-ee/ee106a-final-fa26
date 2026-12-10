"""Bring up only what repose_test needs: MoveIt and the arm executor.

    ros2 launch path_planning repose.launch.py
    ros2 run path_planning repose_test          # in another terminal: it reads the keyboard

No camera, vision node or planner.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type', default='ur7e')
    launch_rviz = LaunchConfiguration('launch_rviz', default='true')

    # MoveIt, which serves /compute_ik and /plan_kinematic_path to the execution node
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')
        ),
        launch_arguments={
            'ur_type': ur_type,
            'launch_rviz': launch_rviz,
        }.items(),
    )

    # Does the IK, the MoveIt planning, the moving and the gripper
    execution_node = Node(
        package='execution',
        executable='arm_executor',
        name='arm_executor',
        output='screen',
    )

    return LaunchDescription([moveit_launch, execution_node])
