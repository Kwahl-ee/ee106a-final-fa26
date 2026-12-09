# execution

The `arm_executor` node. It moves the UR7e's `wrist_3_link` to a pose and opens
or closes the gripper. For each pose it plans with MoveIt (a straight line for
short moves, joint space otherwise), runs the trajectory and reports whether
the wrist ended up within 1 cm.

## Spin up

Start the arm and gripper drivers as in lab 5, then:

```bash
colcon build --packages-select bartender_interfaces execution && source install/setup.bash

# MoveIt, RViz and arm_executor
ros2 launch execution arm_executor.launch.py
```

It prints `arm_executor ready` once MoveIt is up; until then it waits. Launch
arguments: `gripper_open_at_start:=false` if the gripper starts closed,
`arrive_tolerance:=0.01` (the 1 cm, in meters) and `launch_rviz:=false`.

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
| `/compute_ik`, `/plan_kinematic_path`, `/compute_cartesian_path` | service | calls | MoveIt |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action | calls | runs the trajectory |
| `/toggle_gripper` | service | calls | from the gripper driver |
| `/controller_manager/switch_controller` | service | calls | once at startup |

## Complete

- Move to a pose, then check with TF that the wrist is within 1 cm. The action
  result says whether it arrived and how far off it stopped.
- Straight lines: a move of 25 cm or less (`straight_line_max`) is planned
  with `/compute_cartesian_path` and run at 0.3 of MoveIt's speed
  (`straight_line_speed`, with no joint over `max_joint_speed` 0.5 rad/s). If
  the line cannot be solved, or the move is longer, it is an RRTConnect plan
  in joint space.
- A `goto_pose` goal can be cancelled, which stops the arm.
- Any orientation can be asked for, so the planner pours and mixes with plain
  `goto_pose` goals.
- Open and close the gripper. `/toggle_gripper` only toggles, so the node
  tracks the state itself and ignores a repeat command.
- Switches to `scaled_joint_trajectory_controller` at startup, in case the arm
  was last in free drive.
- One motion or gripper command at a time.

## Incomplete

- Moves over 25 cm are planned in joint space, so the tool is not held
  vertical between the start and the goal.
- Gripper state is assumed, not measured. A wrong `gripper_open_at_start`
  flips open and close.
- The `pour_cup` and `mix` actions in the top-level README were never written:
  the planner does both with `goto_pose`.
