# execution

The `arm_executor` node. It moves the UR7e's `wrist_3_link` to a pose and opens
or closes the gripper. For each pose it does the IK, plans with MoveIt, runs
the trajectory and reports whether the wrist ended up within 1 cm.

## Spin up

Start the arm and gripper drivers as in lab 5, then:

```bash
colcon build --packages-select bartender_interfaces execution && source install/setup.bash

# terminal 1: MoveIt
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur7e launch_rviz:=true

# terminal 2
ros2 run execution arm_executor
```

It prints `arm_executor ready` once MoveIt is up; until then it waits. If the
gripper starts closed, add `--ros-args -p gripper_open_at_start:=false`. The
1 cm is the `arrive_tolerance` parameter, in meters.

To try it by hand (the arm will move):

```bash
ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: 0.125, y: 0.611, z: 0.423}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}"
ros2 service call /bartender/close_gripper std_srvs/srv/Trigger
ros2 service call /bartender/open_gripper std_srvs/srv/Trigger
```

## Interfaces

| Name | Kind | Direction | Contents |
| --- | --- | --- | --- |
| `/bartender/goto_pose` | action | serves | `bartender_interfaces/GoToPose`: a `PoseStamped` for `wrist_3_link` in `base_link`. Succeeds once the arm has stopped within 1 cm of it, aborts otherwise |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | serves | `std_srvs/Trigger` |
| `/joint_states`, `/tf` | topic | in | from the arm driver |
| `/compute_ik`, `/plan_kinematic_path` | service | calls | MoveIt |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action | calls | runs the trajectory |
| `/toggle_gripper` | service | calls | from the gripper driver |
| `/controller_manager/switch_controller` | service | calls | once at startup |

## Complete

- Move to a pose: IK, RRTConnect plan in joint space, execute, then check with
  TF that the wrist is within 1 cm. The action result says whether it arrived
  and how far off it stopped.
- Open and close the gripper. `/toggle_gripper` only toggles, so the node
  tracks the state itself and ignores a repeat command.
- Switches to `scaled_joint_trajectory_controller` at startup, in case the arm
  was last in free drive.
- One motion or gripper command at a time.

## Incomplete

- None of this has been built or run since `goto_pose` became an action.
- Joint-space plans only: no straight-line moves, and the tool is not held
  vertical between the start and the goal.
- No pour (tilt) and no mix motion. The `pour_cup` and `mix` actions in the
  top-level README are not written.
- A goal cannot be cancelled once it is accepted.
- The table is not in the MoveIt planning scene.
- Gripper state is assumed, not measured. A wrong `gripper_open_at_start`
  flips open and close.
- No launch file in this package.
