"""Bring up the whole system and make one recipe.

    ros2 launch path_planning bringup.launch.py recipe:=B

`recipe` is the name of an entry in config/recipes.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # -------------------------
    # Declare args
    # -------------------------
    recipe_arg = DeclareLaunchArgument(
        'recipe', default_value='A',
        description='Name of the recipe in recipes.yaml to make')
    recipes_file_arg = DeclareLaunchArgument(
        'recipes_file',
        default_value=os.path.join(
            get_package_share_directory('path_planning'), 'config', 'recipes.yaml'),
        description='YAML file holding the recipes')

    ur_type = LaunchConfiguration('ur_type', default='ur7e')
    launch_rviz = LaunchConfiguration('launch_rviz', default='true')

    # -------------------------
    # Includes
    # -------------------------
    # RealSense D435i on the wrist
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ),
        # TODO (vision): turn on what the detector needs, e.g. 'align_depth.enable': 'true'
    )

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

    # Where the camera sits on the wrist, from the labs' static_tf_transform.py:
    # 2.5 cm along -x and 13 cm along +y of wrist_3_link, with the same orientation.
    # The planner reads this to aim the sweep; the vision node needs it to place the cups.
    camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_tf',
        arguments=[
            '--x', '-0.025', '--y', '0.13', '--z', '0.0',
            '--frame-id', 'wrist_3_link',
            '--child-frame-id', 'camera_depth_optical_frame',
        ],
    )

    # TODO: add the table as a MoveIt obstacle (lab 5's planning_scene_obstacles node).

    # -------------------------
    # Our nodes
    # -------------------------
    # TODO (vision): set `executable` to the real entry point once it exists.
    # It must subscribe to /sweep/image_raw and serve /get_cup_positions. Every image on
    # /sweep/image_raw is taken with the arm stopped and the camera looking straight down.
    vision_node = Node(
        package='vision',
        executable='vision_node',
        name='vision',
        output='screen',
    )

    # Does the IK, the MoveIt planning and the moving. Lives on the nathan_dev branch
    # until that is merged.
    execution_node = Node(
        package='execution',
        executable='arm_executor',
        name='arm_executor',
        output='screen',
    )

    planner_node = Node(
        package='path_planning',
        executable='planner',
        name='planner',
        output='screen',
        parameters=[{
            # value_type=str keeps a recipe called "1" or "no" from turning into a number or bool
            'recipe': ParameterValue(LaunchConfiguration('recipe'), value_type=str),
            'recipes_file': LaunchConfiguration('recipes_file'),
        }],
    )

    # -------------------------
    # Global shutdown on any process exit
    # -------------------------
    shutdown_on_any_exit = RegisterEventHandler(
        OnProcessExit(
            on_exit=[EmitEvent(event=Shutdown(reason='A launched process exited'))]
        )
    )

    return LaunchDescription([
        recipe_arg,
        recipes_file_arg,

        realsense_launch,
        moveit_launch,
        camera_tf_node,
        vision_node,
        execution_node,
        planner_node,

        # Global handler (keep at end)
        shutdown_on_any_exit,
    ])
