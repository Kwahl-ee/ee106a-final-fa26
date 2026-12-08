# path_planning

The `planner` node. It decides where the arm goes: `arm_executor` does the
moving and the vision node does the looking. A run goes:

1. **Sweep.** One pass of the wrist camera over the table, left to right,
   looking straight down. The height and the stops are worked out from the
   table size and the camera's intrinsics so the pass takes in the whole table.
2. **Find.** The planner asks the vision node roughly where everything is.
3. **Refine.** The camera goes straight above each of those places. On arrival
   the planner tells the vision node, which answers with what is there (a cup
   color, or the shaker) and exactly where.
4. **Recipe.** Each cup in the recipe is picked up by its lip, carried to the
   shaker, poured and put back.

Camera images are passed to the vision node all through steps 1 to 3.

**Status: skeleton. It was written on a machine without ROS 2 and has never been
built or run.**

## Startup

All on a lab computer. Every new terminal needs step 3's `source` line.

**1. Check the terminal can see the course packages.** This should print a path:

```bash
ros2 pkg prefix ur7e_utils
```

If it says the package is not found, this terminal has not sourced the course
install. Open a terminal the way you do for the labs and copy its `source`
lines (`grep -n source ~/.bashrc`).

**2. Get the code.**

```bash
git clone <repo url> && cd eecs106a-final-fa26
git checkout Kevin-Planning-Node     # until this branch is merged into main
```

**3. Build and source.** Run from the repository root, not from `src/`:

```bash
colcon build && source install/setup.bash
```

This builds `bartender_interfaces`, `cup_interfaces`, `execution`,
`path_planning` and `vision`. If it stops with
`unexpected keyword argument 'strip_trailing_zero'`, run
`pip3 install --user setuptools==58.2.0` and build again. Re-run this step
after editing any file, including Python ones.

**4. Set up the hardware.** Plug in the RealSense, clear the table area, and
keep a hand on the emergency stop.

**5. Connect to the arm** (terminal 1, leave it running):

```bash
ros2 run ur7e_utils enable_comms
```

Then check, in another terminal, that the arm and the gripper are there:

```bash
ros2 topic echo --once /joint_states
ros2 service list | grep toggle_gripper
```

**6. Launch everything** (terminal 2):

```bash
ros2 launch path_planning bringup.launch.py recipe:=B
```

`recipe` is a name in [config/recipes.yaml](config/recipes.yaml) (A, B or C).
The launch file starts the RealSense, MoveIt with RViz, the wrist-to-camera
transform, the vision node, `arm_executor` and `planner`. If any of them
exits, the whole launch shuts down.

**7. What you should see.** The planner logs `Waiting for ...` until MoveIt,
`/joint_states`, `arm_executor`, the camera's `camera_info` and the camera
transform are up. Then `Sweeping in N stops with the camera H m up`, a
`Moving to ...` line per stop, `N things on the table to look at more
closely`, the position of each cup and the shaker as it is refined, and the
moves for each color in the recipe. It ends with `No jobs left, shutting down.`

Before the first run:

- **Vision:** the launch file expects a `vision_node` executable in the `vision`
  package, which does not exist yet. Until it does, step 6 fails. To try the
  sweep alone, remove `vision_node` from the list at the bottom of
  [bringup.launch.py](launch/bringup.launch.py). The planner then sweeps and
  stops with `/find_cups is not available`.
- **Measurements:** the table, cup, shaker and gripper sizes at the top of
  [planner_node.py](path_planning/planner_node.py) are placeholders.
- **Gripper:** `arm_executor` assumes the gripper starts open. See the
  [execution README](../execution/README.md) if it starts closed, or to run
  `arm_executor` on its own.

## Interfaces

| Name | Kind | Direction | Contents |
| --- | --- | --- | --- |
| `/camera/camera/color/image_raw` | topic | in | camera images |
| `/camera/camera/color/camera_info` | topic | in | camera intrinsics, used to size the sweep |
| `/sweep/image_raw` | topic | out | the camera images, unchanged, from the start of the sweep to the last closer look |
| `/find_cups` | action | calls | `cup_interfaces/FindCups`: sent when the sweep is over; the result is the rough position of everything on the table |
| `/refine_cup` | action | calls | `cup_interfaces/RefineCup`: sent each time the camera has stopped above one rough position; the result is a label (a color, or `shaker`) and the exact position |
| `/bartender/goto_pose` | action | calls | `bartender_interfaces/GoToPose`: a `PoseStamped` for `wrist_3_link` in `base_link`, done once the arm is within 1 cm |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | calls | `std_srvs/Trigger` |
| `/compute_ik`, `/compute_cartesian_path` | service | calls | MoveIt, to check a grasp can be solved before moving |

## Adding jobs

All of this is in [planner_node.py](path_planning/planner_node.py). The planner
keeps a list, `self.job_queue`. `execute_jobs()` takes the first job off the
list and hands it to that job's handler. When the handler is done it calls
`execute_jobs()` again, which starts the next job.

| Job | What it does | Handler |
| --- | --- | --- |
| `Move(x, y, z, label, yaw=0.0, optional=False)` | put `wrist_3_link` there, tool pointing down | `_move` |
| `Look()` | hold still for a moment at a sweep stop | `_look` |
| `Find()` | ask the vision node for the rough positions | `_find` |
| `Refine(x, y)` | tell the vision node the camera is above (x, y), store its answer | `_refine` |
| `StartRecipe()` | stop passing images on and queue the recipe | `_start_recipe` |
| `Ingredient(color, amount)` | expands into the jobs for one cup | `_start_ingredient` |
| `Grip(open=True)` | open or close the gripper | `_grip` |
| `Pour(color, amount, toward)` | tilt the cup (stub) | `_pour` |

### Queue a job that already exists

Put it in the list where it should happen. There are four places:

- `queue_sweep()`: runs once at startup. Sweep stops, then `Find()`.
- `queue_refine()`: runs when the rough positions arrive. A `Move` and a
  `Refine` for each, then `StartRecipe()`.
- `queue_recipe()`: runs once the cups are known. One `Ingredient` per color.
- `plan_ingredient()`: returns the list of jobs for one cup, in order.

For example, to back the arm away after the last cup, at the end of
`queue_recipe()` (the numbers are made up):

```python
self.job_queue.append(Move(0.0, 0.40, 0.50, 'clear of the table'))
```

`Move` positions are for `wrist_3_link` in `base_link`, in meters. The
fingertips are `GRIPPER_LENGTH` below that.

### Add a new kind of job

Four steps, shown for a `Mix` job:

```python
# 1. Describe it, next to the other jobs
@dataclass
class Mix:
    """Swirl the shaker."""

    seconds: float


# 2. Write its handler in Planner. It must finish by calling execute_jobs().
def _mix(self, job):
    self.get_logger().info(f'Mixing for {job.seconds} s')
    ...
    self.execute_jobs()


# 3. Send it to the handler, in execute_jobs()
elif isinstance(job, Mix):
    self._mix(job)


# 4. Queue it, here at the end of queue_recipe()
self.job_queue.append(Mix(seconds=5.0))
```

Rules for a handler:

- **Call `execute_jobs()` exactly once, when the job is really done.** If it is
  never called the planner stops there without an error. For a job that only
  starts something, call it from the callback that reports the result, as
  `_grip` does with `_on_gripped`.
- **Do not sleep or wait in a loop.** Nothing else in the node runs meanwhile.
  To wait for a time, copy `Look`: `_look` sets `self.current` and an end
  time, and `_tick` calls `_finish_current()` once that time has passed. A new
  timed job needs its own branch in `_tick`.
- **To stop the run, call `self._give_up('reason')`** and return without
  calling `execute_jobs()`.
- **To move the arm, queue `Move` jobs** instead of talking to `arm_executor`
  directly. To run them now, put them at the front:
  `self.job_queue = [Move(...), Move(...)] + self.job_queue`.

## Complete

Written, with the logic checked in plain Python against faked ROS modules:

- Recipe loading and validation.
- Single sweep pass, its height and stops worked out from the table size and
  the camera intrinsics, tool pointing straight down.
- Image relay to the vision node from the start of the sweep to the last
  closer look.
- Find, then a closer look at each rough position, nearest first. Rough
  positions off the table are ignored, and places that turn out empty or
  repeat a color are skipped with a warning.
- Lip grasp: pick up at the lip furthest from the shaker, carry in a straight
  line, set the cup back. Falls back to the nearest lip, then skips the color,
  if MoveIt cannot solve the path.
- Launch file and the `cup_interfaces` actions.

## Incomplete

- Pouring is a stub: the cup is carried to the shaker and back without tilting.
- No mixing step.
- The table is not in the MoveIt planning scene.
- A move has no timeout: the planner waits for `arm_executor` to report that
  the arm arrived or failed.
- The tool is only guaranteed vertical at each stop, because `arm_executor`
  plans in joint space between them. Straight lines are sent as 5 cm stops.
