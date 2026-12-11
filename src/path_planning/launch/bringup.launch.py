"""Bring up the whole system and make one recipe.

    ros2 launch path_planning bringup.launch.py recipe:=B
    ros2 launch path_planning bringup.launch.py custom_recipe:="{red: 0.5, blue: 0.25}"

`recipe` is the name of an entry in config/recipes.yaml. `custom_recipe`, if
given, is used instead.

Every run is recorded in ~/bartender_runs/<date>_<time>/ by run_logger
(record:=false to leave it out). Draw one with
python3 scripts/plot_run.py ~/bartender_runs/<run>.

When the planner finishes a run, the arm is tucked away with
`ros2 run ur7e_utils tuck` before everything stops (tuck:=false to leave it
where it is). Not after a run that gave up: the arm stays where it stopped.

To test the looking without picking anything up:

    ros2 launch path_planning bringup.launch.py stop_after:=sweep debug_image:=true
    ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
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
    custom_recipe_arg = DeclareLaunchArgument(
        'custom_recipe', default_value='',
        description='A recipe given directly, e.g. "{red: 0.5, blue: 0.25}". Overrides recipe')
    stop_after_arg = DeclareLaunchArgument(
        'stop_after', default_value='',
        description="'sweep' or 'refine': stop after that step instead of making the recipe")
    debug_image_arg = DeclareLaunchArgument(
        'debug_image', default_value='false',
        description='Have the vision node publish /vision/debug_image')
    use_latest_tf_arg = DeclareLaunchArgument(
        'use_latest_tf', default_value='false',
        description='Vision node: use the newest transform instead of the one at the '
                    'image stamp (for when TF lookups fail with "extrapolation")')
    record_arg = DeclareLaunchArgument(
        'record', default_value='true',
        description='Record the run (events, wrist path, debug images) with run_logger')
    runs_folder_arg = DeclareLaunchArgument(
        'runs_folder', default_value='~/bartender_runs',
        description='run_logger makes a folder for each run in here')
    tuck_arg = DeclareLaunchArgument(
        'tuck', default_value='true',
        description='Tuck the arm away (ros2 run ur7e_utils tuck) after a run that finished')
    vision_params_arg = DeclareLaunchArgument(
        'vision_params',
        default_value=os.path.join(
            get_package_share_directory('vision'), 'config', 'vision_params.yaml'),
        description='Parameter file for the vision node')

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
        # The driver would otherwise publish its own parent for
        # camera_color_optical_frame (camera_link -> ... -> camera_color_optical_frame).
        # camera_tf_node below gives that frame a parent on the wrist, and a frame
        # can only have one parent: with both, TF uses whichever arrived last,
        # and the camera is not connected to the robot half the time.
        # Depth lined up with the color image is what the vision node measures
        # the table height from.
        launch_arguments={
            'publish_tf': 'false',
            'align_depth.enable': 'true',
        }.items(),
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
            '--child-frame-id', 'camera_color_optical_frame',
        ],
    )

    # The table is added to the MoveIt planning scene by the planner at startup.

    # -------------------------
    # Our nodes
    # -------------------------
    # Subscribes to /sweep/image_raw and serves the /find_cups and /refine_cup
    # actions, which are described in cup_interfaces/README.md.
    vision_node = Node(
        package='vision',
        executable='vision_node',
        name='vision',
        output='screen',
        # the two after the file are set from the command line and override it
        parameters=[LaunchConfiguration('vision_params'), {
            'debug_image': ParameterValue(LaunchConfiguration('debug_image'), value_type=bool),
            'use_latest_tf': ParameterValue(
                LaunchConfiguration('use_latest_tf'), value_type=bool),
        }],
    )

    # Does the IK, the MoveIt planning and the moving.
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
            'custom_recipe': ParameterValue(LaunchConfiguration('custom_recipe'), value_type=str),
            'stop_after': ParameterValue(LaunchConfiguration('stop_after'), value_type=str),
        }],
    )

    # Keeps what the planner and the vision node publish on /bartender/events,
    # the wrist's path and the debug images, in a folder for this run
    run_logger_node = Node(
        package='path_planning',
        executable='run_logger',
        name='run_logger',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
        parameters=[{'folder': LaunchConfiguration('runs_folder')}],
    )

    # The course's tuck: sends the arm to its tucked pose through the arm
    # driver, which enable_comms keeps running outside this launch
    tuck_process = ExecuteProcess(
        cmd=['ros2', 'run', 'ur7e_utils', 'tuck'], name='tuck', output='screen')

    # -------------------------
    # Global shutdown on any process exit
    # -------------------------
    def on_exit(event, context):
        # The planner finished its run (exit code 0, not 1 for a run that gave
        # up): tuck the arm first. Everything stops when the tuck exits, or
        # at once when anything else does.
        finished = event.action is planner_node and event.returncode == 0
        if finished and LaunchConfiguration('tuck').perform(context).lower() in ('true', '1'):
            return [tuck_process]
        return [EmitEvent(event=Shutdown(reason='A launched process exited'))]

    shutdown_on_any_exit = RegisterEventHandler(OnProcessExit(on_exit=on_exit))

    return LaunchDescription([
        recipe_arg,
        recipes_file_arg,
        custom_recipe_arg,
        stop_after_arg,
        debug_image_arg,
        use_latest_tf_arg,
        vision_params_arg,
        tuck_arg,
        record_arg,
        runs_folder_arg,

        realsense_launch,
        moveit_launch,
        camera_tf_node,
        vision_node,
        execution_node,
        planner_node,
        run_logger_node,

        # Global handler (keep at end)
        shutdown_on_any_exit,
    ])
