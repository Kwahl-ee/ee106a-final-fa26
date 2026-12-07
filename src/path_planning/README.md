# path_planning

The `planner` node. It sweeps the wrist camera over the table, asks the vision
node where the cups and the shaker are, then makes a recipe by sending poses to
`arm_executor` one at a time.

**Status: skeleton. It was written on a machine without ROS 2 and has never been
built or run.**

## Spin up

On a lab computer, with the arm and gripper drivers started as in lab 5 and the
RealSense plugged in:

```bash
git checkout Kevin-Planning-Node
git merge origin/nathan_dev      # arm_executor lives there until it is merged
colcon build && source install/setup.bash
ros2 launch path_planning bringup.launch.py recipe:=B
```

`recipe` is a name in [config/recipes.yaml](config/recipes.yaml) (A, B or C).
The launch file starts the RealSense, MoveIt with RViz, the wrist-to-camera
transform, the vision node, `arm_executor` and `planner`.

Before the first run:

- **Vision:** the launch file expects a `vision_node` executable in the `vision`
  package, which does not exist yet. Until it does, the launch fails.
- **Measurements:** the table, cup, shaker and gripper sizes at the top of
  [planner_node.py](path_planning/planner_node.py) are placeholders.

## Interfaces

| Name | Kind | Direction | Contents |
| --- | --- | --- | --- |
| `/camera/camera/color/image_raw` | topic | in | camera images |
| `/sweep/image_raw` | topic | out | images taken while stopped and looking straight down |
| `/get_cup_positions` | service | calls | `cup_interfaces/GetCupPositions`: cups and shaker in `base_link`, NaN if not seen |
| `/bartender/goto_pose` | topic | out | `PoseStamped` for `wrist_3_link` in `base_link` |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | calls | `std_srvs/Trigger` |
| `/compute_ik`, `/compute_cartesian_path` | service | calls | MoveIt, to check a grasp can be solved before moving |

## Complete

Written, with the logic checked in plain Python against faked ROS modules:

- Recipe loading and validation.
- One-pass sweep grid from the table size and the D435i field of view, tool
  pointing straight down.
- Image relay to the vision node, only while the arm is stopped at a sweep stop.
- Locate call, with every cup and shaker position logged.
- Lip grasp: pick up at the lip furthest from the shaker, carry in a straight
  line, set the cup back. Falls back to the nearest lip, then skips the color,
  if MoveIt cannot solve the path.
- Launch file and the `cup_interfaces` message and service.

## Incomplete

- Pouring is a stub: the cup is carried to the shaker and back without tilting.
- No mixing step.
- The table is not in the MoveIt planning scene.
- `arm_executor` gives no "done" signal, so arrival is guessed from TF: within
  3 cm of the target and joints stopped, with a 30 s timeout.
- The tool is only guaranteed vertical at each stop, because `arm_executor`
  plans in joint space between them. Straight lines are sent as 5 cm stops.
