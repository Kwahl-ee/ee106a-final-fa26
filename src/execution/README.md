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
| `/bartender/goto_pose` | action | serves | `bartender_interfaces/GoToPose`: a `PoseStamped` for `wrist_3_link` in `base_link`, and `direct`, `max_joint_speed`, `max_joint_accel` and `via` (see below). Succeeds once the arm has stopped within 1 cm of it, aborts otherwise, with the reason in the result's `message` |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | serves | `std_srvs/Trigger` |
| `/joint_states`, `/tf` | topic | in | from the arm driver: the start of every plan and IK seed, and the arrival check (`base_link` ← `wrist_3_link`) |
| `/compute_ik` | service | calls | MoveIt: the joint solution for a pose (lab 5's `IKPlanner`) |
| `/plan_kinematic_path` | service | calls | MoveIt: an RRTConnect plan in joint space (lab 5) |
| `/compute_cartesian_path` | service | calls | MoveIt: a straight line of the wrist (lab 3) |
| `/check_state_validity` | service | calls | MoveIt: collision check of a direct move, one state at a time |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action | calls | runs the trajectory |
| `/toggle_gripper` | service | calls | from the gripper driver |
| `/controller_manager/switch_controller` | service | calls | once at startup |

## Complete

- Move to a pose, then check with TF that the wrist is within 1 cm. The action
  result says whether it arrived and how far off it stopped.
- Straight lines: a move of 25 cm or less (`straight_line_max`) is planned
  with `/compute_cartesian_path` and run at 0.6 of MoveIt's speed
  (`straight_line_speed`, with no joint over `max_joint_speed` 1.2 rad/s; a
  goal that asks for its own `max_joint_speed` runs that much faster or
  slower, up to `joint_speed_limit`). If
  the line cannot be solved, or the move is longer, it is an RRTConnect plan
  in joint space.
- Direct moves: a goal with `direct: true` is run as a straight line in joint
  space, with every joint turning steadily from where it is to where it has
  to be. It is one move however long it is: the speed ramps up, holds and
  ramps down once. No joint goes over `max_joint_speed` (1.2 rad/s) or
  `max_joint_accel` (3.0 rad/s²), and a tool that points straight down at
  both ends points straight down all the way.
  The wrist swings on a gentle curve, not a straight line: about 2 cm off the
  line on a 27 cm move. Before moving, every 0.05 rad of the line is checked
  with `/check_state_validity`, one request at a time (sent all at once, the
  first ones are dropped and never answered). If something is in the way, or a joint would
  turn more than `direct_max_turn` (2 rad, the arm flipping over; the base
  may turn up to half a turn), the move is planned as if `direct` were false.
  The goal's `max_joint_speed` and `max_joint_accel` replace those two limits
  for that move, up to `joint_speed_limit` (2.4 rad/s) and
  `joint_accel_limit` (54.0 rad/s², was 6.0, 9.0 and 36.0: raised for the stirring and for carrying a cup). The IK starts from the current joints
  with the base turned to face the goal, so a goal that is the current pose
  turned about the base turns the base joint alone. An IK answer with the
  base more than `ik_max_base_off` (1.2 rad) from facing the goal is the arm
  reaching back over its shoulder, and getting there swings it most of a
  turn round the robot: the IK is tried again from seeds with wrist_1 turned
  a quarter turn either way, and if every answer is like that the move is
  refused, the fallback planning included. The planner uses direct
  moves to sweep the camera over the table and to get above each thing.
- Via poses: a direct goal can list poses to pass through without stopping.
  Each is solved with IK starting from the one before, and the arm follows a
  smooth curve through all of them in joint space, slowed where it bends so
  no joint goes over the acceleration limit. If any pose has no IK, a joint
  would turn more than 1.0 rad between two of them (`VIA_MAX_STEP`, was 0.5:
  it catches the IK jumping to another arm configuration, it is not a limit
  of the arm), or something is in the
  way, the goal fails and the arm does not move. The planner uses this to
  stir the shaker, and to tip and carry a cup for pouring.
- Why a move failed: the result's `message` says it, e.g. `No IK answer at
  (x, y, z) for a direct move`, `MoveIt could not plan a path there`,
  `Execution failed, code N: ...`. Kept in `fail_reason` by `_fail`, which
  also logs it.
- Kept over the front of the robot: on every move the base joint stays
  within `pan_limit_deg` (50°) of `pan_front_deg` (285°, the hand straight
  out over the table; whole turns do not count), and the second joint
  (`shoulder_lift`, -90° upright) goes no further back than
  `lift_back_limit_deg` (-75°). IK answers outside are passed over, direct
  moves refused, a straight line that leaves them is planned instead, and
  MoveIt plans with both as path constraints (a plan that leaves them is
  planned again, up to three times). A move that starts outside is let
  through. 0 for `pan_limit_deg`, or 0 or more for `lift_back_limit_deg`,
  turns that limit off. Not tried on the robot.
- The last joint may go faster: on a direct move wrist_3, which turns the
  tool about its own axis, gets up to `wrist_3_pace` (2.0) times the speed
  and acceleration limits of the other joints, but never over
  `joint_speed_limit` or `joint_accel_limit`: at 4.8 rad/s the trajectory
  controller aborted with a path tolerance violation. So only moves that
  ask for less than those limits gain. Not tried on the robot.
- A `goto_pose` goal can be cancelled, which stops the arm.
- Any orientation can be asked for, so the planner pours and mixes with plain
  `goto_pose` goals.
- Open and close the gripper. `/toggle_gripper` only toggles, so the node
  tracks the state itself and ignores a repeat command.
- Switches to `scaled_joint_trajectory_controller` at startup, in case the arm
  was last in free drive.
- One motion or gripper command at a time.

## Incomplete

- Moves over 25 cm without `direct` are RRTConnect plans, so the tool is not
  held vertical between the start and the goal. A `direct` move that is
  blocked falls back to the same.
- Direct moves have only been checked against a model of the arm, not run on
  the robot.
- Gripper state is assumed, not measured. A wrong `gripper_open_at_start`
  flips open and close.
- The `pour_cup` and `mix` actions in the top-level README were never written:
  the planner does both with `goto_pose`.
